from __future__ import annotations

import json

import pytest

from uipc import Exception as UIPCException
from uipc import Scene, SceneIO, view
from uipc.cli.config_schema import main as config_schema_main


def test_scene_config_schema_matches_public_defaults() -> None:
    schema = Scene.config_schema()
    entries = schema["entries"]

    assert schema["schemaVersion"] == 1
    assert schema["strictUnknownKeys"] is True
    assert len(entries) == 54
    assert entries["diff_sim/linear_system/tol_rate"]["default"] == 1e-14
    assert entries["diff_sim/linear_system/max_iter"]["default"] == 30000
    assert entries["diff_sim/linear_system/use_cuda_graph"]["default"] == 2
    assert entries["diff_sim/linear_system/use_cuda_graph"]["enum"] == [0, 1, 2]
    assert entries["dt"]["default"] == pytest.approx(0.01)
    assert entries["dt"]["exclusiveMinimum"] == 0.0
    assert entries["gravity"]["componentCount"] == 3
    assert entries["newton/use_adaptive_tol"]["status"] == "reserved"
    assert entries["line_search/cubic_refinement"]["default"] == 0
    assert entries["linear_system/keep_preconditioner"]["default"] == 0
    assert entries["sanity_check/mode"]["enum"] == ["normal", "quiet"]
    assert entries["contact/friction_model"]["default"] == "ipc_friction"
    assert entries["contact/friction_model"]["enum"] == [
        "ipc_friction",
        "al_friction",
    ]
    assert entries["contact/al-ipc/mu_scale_mode"]["default"] == "per_vertex"
    assert entries["contact/al-ipc/mu_scale_mode"]["enum"] == [
        "diag_norm",
        "per_vertex",
    ]
    assert entries["contact/al-ipc/mu_scale_diag_norm"]["default"] == pytest.approx(0.1)

    collision = entries["collision_detection/method"]
    conditional = collision["conditionalValues"]
    assert conditional["backend"] == "cuda"
    assert conditional["buildOption"] == "UIPC_WITH_CUDA_LEGACY_COLLISION"
    assert collision["enum"][0] == "info_stackless_bvh"
    for legacy_method in conditional["values"]:
        assert (legacy_method in collision["enum"]) is conditional["enabled"]

    for entry in entries.values():
        assert {
            "default",
            "type",
            "storageType",
            "description",
            "consumers",
            "lifecycle",
            "status",
        } <= entry.keys()


@pytest.mark.parametrize(
    "mutate",
    [
        lambda config: config.__setitem__("dt", 0.0),
        lambda config: config["integrator"].__setitem__("type", "rk4"),
        lambda config: config["newton"].__setitem__("use_adaptive_tol", 1),
        # A relative override still requires a valid stored absolute distance.
        lambda config: config["contact"].update(d_hat=0.0, d_hat_relative=1e-3),
        lambda config: config["contact"].__setitem__(
            "friction_model", "unknown_friction"
        ),
        lambda config: config["contact"]["al-ipc"].__setitem__(
            "mu_scale_mode", "unknown"
        ),
    ],
)
def test_scene_config_rejects_invalid_values(mutate) -> None:
    config = Scene.default_config()
    mutate(config)
    with pytest.raises(UIPCException):
        Scene(config)


@pytest.mark.parametrize(
    "config",
    [
        None,
        [],
        42,
        {"contact": 1},
        {"newton": {"max_iter": True}},
        {"dt": True},
        {"dt": "0.25"},
        {"dt": None},
        {"integrator": {"type": {}}},
        {"contact": {"enable": 0.6}},
        {"newton": {"max_iter": 1.7}},
        {"newton": {"max_iter": 2**32 + 4}},
        {"newton": {"max_iter": -(2**32) + 4}},
        {"gravity": [1.0, 2.0, 3.0]},
        {"gravity": [[1.0, 2.0, 3.0]]},
        {"gravity": [[1.0], [True], [3.0]]},
        {"gravity": [[1.0], [float("nan")], [3.0]]},
    ],
)
def test_scene_config_rejects_invalid_input_before_conversion(config) -> None:
    with pytest.raises(UIPCException):
        Scene(config)


@pytest.mark.parametrize(
    "config",
    [
        {"extras/strict_mode/enable": 1},
        {"contact": {"friction/enable": 0}},
        {"newton/max_iter": 2, "newton": {"max_iter": 3}},
    ],
)
def test_scene_config_requires_nested_keys(config) -> None:
    with pytest.raises(UIPCException, match="nested"):
        Scene(config)


def test_scene_config_partial_input_preserves_flags_and_numbers() -> None:
    scene = Scene(
        {
            "contact": {"enable": False},
            "extras": {"strict_mode": {"enable": True}},
            "gravity": [[1], [2], [3]],
            "newton": {"max_iter": 2**31 - 1},
        }
    )
    assert scene.config().find("contact/enable").view().item() == 0
    assert scene.config().find("extras/strict_mode/enable").view().item() == 1
    assert scene.config().find("gravity").view().reshape(-1).tolist() == [1, 2, 3]
    assert scene.config().find("newton/max_iter").view().item() == 2**31 - 1
    scene.validate_config()


def test_scene_config_checks_every_registered_leaf() -> None:
    entries = Scene.config_schema()["entries"]
    defaults = Scene({})
    for path, entry in entries.items():
        assert defaults.config().find(path) is not None, path
        config = {}
        group = config
        *parents, key = path.split("/")
        for parent in parents:
            group = group.setdefault(parent, {})
        group[key] = {"bad": 1}
        with pytest.raises(UIPCException, match=path):
            Scene(config)

        if entry.get("acceptsBoolean"):
            assert entry["enum"] == [0, 1]
            for flag in (False, True):
                group[key] = flag
                scene = Scene(config)
                assert scene.config().find(path).view().item() == int(flag), path
        else:
            group[key] = True
            with pytest.raises(UIPCException, match=path):
                Scene(config)


@pytest.mark.parametrize(
    "friction,resistance",
    [
        (-0.1, 1e6),
        (float("nan"), 1e6),
        (float("inf"), 1e6),
        (0.1, float("nan")),
        (0.1, float("inf")),
        (0.1, -float("inf")),
    ],
)
def test_invalid_contact_coefficients_leave_table_unchanged(
    friction, resistance
) -> None:
    scene = Scene()
    table = scene.contact_tabular()
    a, b = table.create("a"), table.create("b")
    table.default_model(0.0, -1.0)
    with pytest.raises(UIPCException):
        table.default_model(friction, resistance)
    with pytest.raises(UIPCException):
        table.insert(a, b, friction, resistance)
    assert table.contact_models().find("friction_rate").view().size == 1
    assert table.default_model().friction_rate() == 0.0
    assert table.at(a.id(), b.id()).resistance() == -1.0
    table.insert(a, b, 0.3, -1.0)
    restored = SceneIO.from_json(SceneIO(scene).to_json())
    assert restored.contact_tabular().at(a.id(), b.id()).resistance() == -1.0


@pytest.mark.parametrize(
    "name,value", [("friction_rate", -0.1), ("resistance", float("nan"))]
)
def test_contact_attribute_validation_before_init_and_snapshot(name, value) -> None:
    scene = Scene()
    view(scene.contact_tabular().contact_models().find(name))[0] = value
    with pytest.raises(UIPCException):
        scene.validate_config()
    with pytest.raises(UIPCException):
        SceneIO(scene).to_json()


def test_config_schema_cli_selects_one_key(capsys) -> None:
    assert config_schema_main(["dt"]) == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["default"] == pytest.approx(0.01)
    assert payload["unit"] == "s"


@pytest.mark.parametrize("key,default", [("d_hat", 0.01), ("d_hat_relative", 0.0)])
def test_contact_distance_cli_explains_the_override(capsys, key, default) -> None:
    # A single-key lookup must tell callers how to return to absolute distance.
    assert config_schema_main([f"contact/{key}"]) == 0
    entry = json.loads(capsys.readouterr().out)
    assert entry["default"] == pytest.approx(default)
    assert "d_hat_relative = 0.0" in entry["description"]
    assert "overrides" in entry["description"]
