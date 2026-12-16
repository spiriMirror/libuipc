import polyscope as ps
from uipc import Scene, SceneIO, Vector3, view
from uipc import builtin
from uipc import core
from uipc.backend import SceneVisitor
from uipc.geometry import SimplicialComplexSlot, SimplicialComplex, extract_surface, apply_transform, merge
from typing import Callable, Literal
import numpy as np

# only export SceneGUI
__all__ = ['SceneGUI']

_EYE4 = np.eye(4, dtype=np.float64)


class _SceneGUIMerge:
    def __init__(self, scene: Scene):
        self.scene = scene
        self.scene_io = SceneIO(scene)
        self.trimesh: ps.SurfaceMesh = None
        self.linemesh: ps.CurveNetwork = None
        self.pointcloud: ps.PointCloud = None
        self._edge_width: float | None = None
        self._tri_cache = core.SceneSurfaceCache(scene, 2)
        self._line_cache = core.SceneSurfaceCache(scene, 1)
        self._point_cache = core.SceneSurfaceCache(scene, 0)

    def _sync_trimesh(self, force_register: bool = False) -> None:
        if force_register:
            self._tri_cache.invalidate()
        status = self._tri_cache.update()
        update_status = core.SceneSurfaceCache.UpdateStatus
        if status == update_status.TopologyRebuilt:
            edge_width = self._edge_width
            if (
                edge_width is None
                and self.trimesh is not None
                and hasattr(self.trimesh, 'get_edge_width')
            ):
                edge_width = self.trimesh.get_edge_width()
            pos = self._tri_cache.positions().reshape(-1, 3)
            if pos.shape[0] != 0:
                surf = self._tri_cache.surface()
                self.trimesh = ps.register_surface_mesh(
                    'trimesh', pos, surf.triangles().topo().view().reshape(-1, 3)
                )
                if edge_width is not None:
                    self.trimesh.set_edge_width(edge_width)
            elif self.trimesh is not None:
                ps.remove_surface_mesh('trimesh', error_if_absent=False)
                self.trimesh = None
        elif status == update_status.PositionsUpdated and self.trimesh is not None:
            self.trimesh.update_vertex_positions(
                self._tri_cache.positions().reshape(-1, 3)
            )

    def _sync_linemesh(self, force_register: bool = False) -> None:
        if force_register:
            self._line_cache.invalidate()
        status = self._line_cache.update()
        update_status = core.SceneSurfaceCache.UpdateStatus
        if status == update_status.TopologyRebuilt:
            pos = self._line_cache.positions().reshape(-1, 3)
            if pos.shape[0] != 0:
                surf = self._line_cache.surface()
                self.linemesh = ps.register_curve_network(
                    'linemesh', pos, surf.edges().topo().view().reshape(-1, 2)
                )
                thickness = surf.vertices().find(builtin.thickness)
                if thickness is not None:
                    self.linemesh.set_radius(thickness.view()[0], relative=False)
            elif self.linemesh is not None:
                ps.remove_curve_network('linemesh', error_if_absent=False)
                self.linemesh = None
        elif status == update_status.PositionsUpdated and self.linemesh is not None:
            self.linemesh.update_node_positions(
                self._line_cache.positions().reshape(-1, 3)
            )

    def _sync_pointcloud(self, force_register: bool = False) -> None:
        if force_register:
            self._point_cache.invalidate()
        status = self._point_cache.update()
        update_status = core.SceneSurfaceCache.UpdateStatus
        if status == update_status.TopologyRebuilt:
            pos = self._point_cache.positions().reshape(-1, 3)
            if pos.shape[0] != 0:
                surf = self._point_cache.surface()
                self.pointcloud = ps.register_point_cloud('pointcloud', pos)
                thickness = surf.vertices().find(builtin.thickness)
                if thickness is not None:
                    self.pointcloud.add_scalar_quantity('thickness', thickness.view())
                    self.pointcloud.set_point_radius_quantity('thickness', False)
            elif self.pointcloud is not None:
                ps.remove_point_cloud('pointcloud', error_if_absent=False)
                self.pointcloud = None
        elif status == update_status.PositionsUpdated and self.pointcloud is not None:
            self.pointcloud.update_point_positions(
                self._point_cache.positions().reshape(-1, 3)
            )

    def register(self) -> tuple[ps.SurfaceMesh, ps.CurveNetwork, ps.PointCloud]:
        self._sync_trimesh(force_register=True)
        self._sync_linemesh(force_register=True)
        self._sync_pointcloud(force_register=True)
        return self.trimesh, self.linemesh, self.pointcloud

    def update(self):
        self._sync_trimesh()
        self._sync_linemesh()
        self._sync_pointcloud()

    def set_edge_width(self, width: float):
        self._edge_width = width
        if self.trimesh is not None:
            self.trimesh.set_edge_width(width)


class _SceneGUISplit:
    def __init__(self, scene: Scene):
        self.scene_visitor = SceneVisitor(scene)
        self.tetmeshes: dict[int, tuple[SimplicialComplexSlot, ps.VolumeMesh]] = {}
        self.trimeshes: dict[int, tuple[SimplicialComplexSlot, ps.SurfaceMesh]] = {}
        self.linemeshes: dict[int, tuple[SimplicialComplexSlot, ps.CurveNetwork]] = {}
        self.pointclouds: dict[int, tuple[SimplicialComplexSlot, ps.PointCloud]] = {}
        self._topo_sig: dict[int, tuple] = {}
        self._edge_width: float | None = None

    @staticmethod
    def _slot_stamp(slot) -> int:
        return slot.modified_nanoseconds() if slot is not None else -1

    @classmethod
    def _geo_sig(cls, geo: SimplicialComplex) -> tuple:
        dim = geo.dim()
        if dim == 3:
            n_cells = geo.tetrahedra().size()
            is_surf = geo.tetrahedra().find(builtin.is_surf)
            topo_stamp = cls._slot_stamp(geo.tetrahedra().topo())
        elif dim == 2:
            n_cells = geo.triangles().size()
            is_surf = geo.triangles().find(builtin.is_surf)
            topo_stamp = cls._slot_stamp(geo.triangles().topo())
        elif dim == 1:
            n_cells = geo.edges().size()
            is_surf = geo.edges().find(builtin.is_surf)
            topo_stamp = cls._slot_stamp(geo.edges().topo())
        else:
            n_cells = geo.vertices().size()
            is_surf = geo.vertices().find(builtin.is_surf)
            topo_stamp = -1
        thickness_stamp = (
            cls._slot_stamp(geo.vertices().find(builtin.thickness))
            if dim <= 1
            else -1
        )
        return (
            dim,
            geo.instances().size(),
            geo.vertices().size(),
            n_cells,
            cls._slot_stamp(is_surf),
            topo_stamp,
            thickness_stamp,
        )

    @staticmethod
    def _transformed_positions(geo: SimplicialComplex) -> np.ndarray:
        pos = geo.positions().view().reshape(-1, 3)
        n_inst = geo.instances().size()
        if n_inst == 0:
            return np.empty((0, 3), dtype=pos.dtype)
        transforms = geo.transforms().view().reshape(n_inst, 4, 4)
        if n_inst == 1:
            t = transforms[0]
            if np.array_equal(t, _EYE4):
                return pos
            return pos @ t[:3, :3].T + t[:3, 3]
        return (
            np.einsum('nij,vj->nvi', transforms[:, :3, :3], pos)
            + transforms[:, None, :3, 3]
        ).reshape(-1, 3)

    def register(self) -> None:
        for geo_slot in self.scene_visitor.geometries():
            if isinstance(geo_slot, SimplicialComplexSlot):
                self._register_slot(geo_slot)

    def _register_slot(self, geo_slot: SimplicialComplexSlot) -> None:
        geo: SimplicialComplex = geo_slot.geometry()
        if geo.instances().size() == 0:
            return
        if geo.dim() == 3:
            self._register_tetmesh(geo_slot)
        elif geo.dim() == 2:
            self._register_trimesh(geo_slot)
        elif geo.dim() == 1:
            self._register_linemesh(geo_slot)
        elif geo.dim() == 0:
            self._register_pointcloud(geo_slot)

    def _register_tetmesh(self, geo_slot: SimplicialComplexSlot):
        id = geo_slot.id()
        geo = geo_slot.geometry()
        is_surf = geo.tetrahedra().find(builtin.is_surf)
        if is_surf is not None:
            sig = self._geo_sig(geo)
            geo = self.process_instance(geo)
            ps_volume_mesh = ps.register_volume_mesh(
                f'{id}',
                geo.positions().view().reshape(-1, 3),
                geo.tetrahedra().topo().view().reshape(-1, 4),
            )
            if self._edge_width is not None:
                ps_volume_mesh.set_edge_width(self._edge_width)
            self.tetmeshes[id] = (geo_slot, ps_volume_mesh)
            self._topo_sig[id] = sig

    def _register_trimesh(self, geo_slot: SimplicialComplexSlot):
        id = geo_slot.id()
        geo = geo_slot.geometry()
        is_surf = geo.triangles().find(builtin.is_surf)
        if is_surf is not None:
            sig = self._geo_sig(geo)
            geo = self.process_instance(geo)
            ps_trimesh = ps.register_surface_mesh(
                f'{id}',
                geo.positions().view().reshape(-1, 3),
                geo.triangles().topo().view().reshape(-1, 3),
            )
            if self._edge_width is not None:
                ps_trimesh.set_edge_width(self._edge_width)
            self.trimeshes[id] = (geo_slot, ps_trimesh)
            self._topo_sig[id] = sig

    def _register_linemesh(self, geo_slot: SimplicialComplexSlot):
        id = geo_slot.id()
        geo = geo_slot.geometry()
        is_surf = geo.edges().find(builtin.is_surf)
        if is_surf is not None:
            sig = self._geo_sig(geo)
            geo = self.process_instance(geo)
            ps_curve_network = ps.register_curve_network(
                f'{id}',
                geo.positions().view().reshape(-1, 3),
                geo.edges().topo().view().reshape(-1, 2),
            )
            thickness = geo.vertices().find(builtin.thickness)
            if thickness is not None and geo.vertices().size() > 0:
                ps_curve_network.set_radius(thickness.view()[0], relative=False)
            self.linemeshes[id] = (geo_slot, ps_curve_network)
            self._topo_sig[id] = sig

    def _register_pointcloud(self, geo_slot: SimplicialComplexSlot):
        id = geo_slot.id()
        geo = geo_slot.geometry()
        is_surf = geo.vertices().find(builtin.is_surf)
        if is_surf is not None:
            sig = self._geo_sig(geo)
            geo = self.process_instance(geo)
            ps_point_cloud = ps.register_point_cloud(
                f'{id}', geo.positions().view().reshape(-1, 3)
            )
            thickness = geo.vertices().find(builtin.thickness)
            if thickness is not None:
                ps_point_cloud.add_scalar_quantity('thickness', thickness.view())
                ps_point_cloud.set_point_radius_quantity('thickness', False)
            self.pointclouds[id] = (geo_slot, ps_point_cloud)
            self._topo_sig[id] = sig

    def process_instance(self, geo: SimplicialComplex):
        if geo.instances().size() >= 1:
            split_geos: list[SimplicialComplex] = apply_transform(geo)
            return merge(split_geos)
        else:
            return geo

    def update(self):
        current_slots: dict[int, SimplicialComplexSlot] = {}
        for geo_slot in self.scene_visitor.geometries():
            if isinstance(geo_slot, SimplicialComplexSlot):
                current_slots[geo_slot.id()] = geo_slot

        for store, remover in (
            (self.tetmeshes, ps.remove_volume_mesh),
            (self.trimeshes, ps.remove_surface_mesh),
            (self.linemeshes, ps.remove_curve_network),
            (self.pointclouds, ps.remove_point_cloud),
        ):
            for gid in list(store.keys()):
                if gid not in current_slots:
                    remover(f'{gid}', error_if_absent=False)
                    del store[gid]
                    self._topo_sig.pop(gid, None)

        for gid, geo_slot in current_slots.items():
            if gid not in self._topo_sig:
                self._register_slot(geo_slot)

        for expected_dim, store, remover, reg_fn, updater_attr in (
            (
                3,
                self.tetmeshes,
                ps.remove_volume_mesh,
                self._register_tetmesh,
                'update_vertex_positions',
            ),
            (
                2,
                self.trimeshes,
                ps.remove_surface_mesh,
                self._register_trimesh,
                'update_vertex_positions',
            ),
            (
                1,
                self.linemeshes,
                ps.remove_curve_network,
                self._register_linemesh,
                'update_node_positions',
            ),
            (
                0,
                self.pointclouds,
                ps.remove_point_cloud,
                self._register_pointcloud,
                'update_point_positions',
            ),
        ):
            for gid, (_, ps_mesh) in list(store.items()):
                geo_slot = current_slots.get(gid)
                if geo_slot is None:
                    continue
                geo = geo_slot.geometry()
                sig = self._geo_sig(geo)
                has_surf = sig[4] != -1
                if (
                    geo.dim() != expected_dim
                    or geo.instances().size() == 0
                    or not has_surf
                ):
                    remover(f'{gid}', error_if_absent=False)
                    del store[gid]
                    self._topo_sig.pop(gid, None)
                    self._register_slot(geo_slot)
                elif sig != self._topo_sig.get(gid):
                    reg_fn(geo_slot)
                else:
                    store[gid] = (geo_slot, ps_mesh)
                    getattr(ps_mesh, updater_attr)(
                        self._transformed_positions(geo)
                    )

    def set_edge_width(self, width):
        self._edge_width = width
        for id, (geo_slot, ps_mesh) in self.tetmeshes.items():
            ps_mesh.set_edge_width(width)
        for id, (geo_slot, ps_mesh) in self.trimeshes.items():
            ps_mesh.set_edge_width(width)

class SceneGUI:
    def __init__(self, scene:Scene, surf_type:Literal['merge', 'split']='merge'):
        self.scene = scene
        self._scene_config_entries = Scene.config_schema().get('entries', {})
        self.surf_type = surf_type  # default type for registration, can be 'merge' or 'split'
        if surf_type == 'merge':
            self.gui = _SceneGUIMerge(scene)
        elif surf_type == 'split':
            self.gui = _SceneGUISplit(scene)
    
    def register(self, ground_name='ground')->tuple[ps.SurfaceMesh, ps.CurveNetwork, ps.PointCloud] | None:
        self._set_ground(ground_name)
        return self.gui.register()
    
    def _set_ground(self, ground_name):
        objs = self.scene.objects().find(ground_name)
        if len(objs) == 0:
            ps.set_ground_plane_mode("none")
            return

        ground_obj:core.Object = objs[0]
        ids = ground_obj.geometries().ids()
        if len(ids) == 0:
            ps.set_ground_plane_mode("none")
            return

        id = ids[0]
        geo_slot, rest_geo_slot = self.scene.geometries().find(id)
        if geo_slot is None:
            ps.set_ground_plane_mode("none")
            return

        P = geo_slot.geometry().instances().find('P')
        N = geo_slot.geometry().instances().find('N')
        if P is None or N is None:
            ps.set_ground_plane_mode("none")
            return

        normal = N.view()[0]
        normal = normal.flatten()
        if np.allclose(normal, [0, 1, 0]):
            ps.set_up_dir("y_up")
            height = float(P.view()[0][1][0])
        elif np.allclose(normal, [1, 0, 0]):
            ps.set_up_dir("x_up")
            height = float(P.view()[0][0][0])
        elif np.allclose(normal, [0, 0, 1]):
            ps.set_up_dir("z_up")
            height = float(P.view()[0][2][0])
        else:
            ps.set_ground_plane_mode("none")
            return
        ps.set_ground_plane_mode("tile_reflection")
        ps.set_ground_plane_height(height)

    def update(self):
        self.gui.update()
    
    def set_edge_width(self, width:float):
        self.gui.set_edge_width(width)
    
    def show(
        self,
        imgui,
        *,
        current_name: str | None = None,
        source_dir: str = '',
        scene_file: str = '',
        on_save_scene: Callable[[], None] | None = None,
    ) -> None:
        """Render all scene-related information panels."""
        imgui.TextUnformatted(f'Current Asset: {current_name or ""}')
        imgui.InputText(
            'Source Dir',
            source_dir,
            imgui.ImGuiInputTextFlags_ReadOnly,
        )
        imgui.InputText(
            'Scene File',
            scene_file,
            imgui.ImGuiInputTextFlags_ReadOnly,
        )

        if on_save_scene is not None and imgui.Button('Save Scene'):
            on_save_scene()

        imgui.Separator()
        
        if imgui.CollapsingHeader('Scene Config'):
            self._show_scene_config(imgui, self.scene.config())

        if imgui.CollapsingHeader('Contact Tabular'):
            self._show_contact_tabular(imgui, self.scene.contact_tabular())

        if imgui.CollapsingHeader('Animator'):
            self._show_animator_info(imgui)


    def _show_scene_config(self, imgui, cfg) -> None:
        """Render scene config by traversing config keys dynamically."""
        def _try_vec3(raw) -> list[float] | None:
            try:
                return [float(raw[0][0]), float(raw[1][0]), float(raw[2][0])]
            except Exception:
                return None

        def _show_scalar(path: str, label: str) -> None:
            attr = cfg.find(path)
            if attr is None:
                imgui.TextUnformatted(f'{label}: <missing>')
                return

            widget_label = f'{label}##{path}'
            slot = view(attr)
            raw = slot[0]
            try:
                type_name = str(attr.type_name())
            except Exception:
                type_name = ''
            t_upper = type_name.upper()

            metadata = self._scene_config_entries.get(path, {})
            if metadata.get('status') != 'active':
                imgui.InputText(
                    widget_label,
                    str(raw),
                    imgui.ImGuiInputTextFlags_ReadOnly,
                )
                return

            if 'STRING' in t_upper or isinstance(raw, str):
                imgui.InputText(widget_label, raw, imgui.ImGuiInputTextFlags_ReadOnly)
                return

            if isinstance(raw, (bool, np.bool_)):
                cur = bool(raw)
                changed, new_val = imgui.Checkbox(widget_label, cur)
                if changed:
                    slot[0] = int(new_val)
                return

            if path.endswith('/enable') or path == 'enable':
                try:
                    cur = bool(int(raw))
                    changed, new_val = imgui.Checkbox(widget_label, cur)
                    if changed:
                        slot[0] = int(new_val)
                    return
                except Exception:
                    pass

            if 'VECTOR3' in t_upper and 'VECTOR3I' not in t_upper:
                vec3 = _try_vec3(raw)
                if vec3 is None:
                    imgui.InputText(
                        widget_label,
                        str(raw),
                        imgui.ImGuiInputTextFlags_ReadOnly,
                    )
                    return
                changed, new_g = imgui.DragFloat3(
                    widget_label, vec3, 0.1, -100.0, 100.0, '%.2f'
                )
                if changed:
                    slot[0] = Vector3.Values(new_g)
                return

            if (
                'FLOAT' in t_upper
                or ('VECTOR' in t_upper and 'VECTOR3I' not in t_upper and 'VECTOR2I' not in t_upper and 'VECTOR4I' not in t_upper)
                or 'MATRIX' in t_upper
                or isinstance(raw, (float, np.floating))
            ):
                if not np.isscalar(raw):
                    imgui.InputText(
                        widget_label,
                        str(raw),
                        imgui.ImGuiInputTextFlags_ReadOnly,
                    )
                    return
                cur = float(raw)
                changed, new_val = imgui.InputFloat(
                    widget_label, cur, 0.0, 0.0, '%.6g'
                )
                if changed:
                    slot[0] = new_val
                if path == 'contact/d_hat_relative':
                    imgui.TextWrapped(metadata['description'])
                return

            if (
                any(tok in t_upper for tok in ('I32', 'I64', 'U32', 'U64', 'VECTOR2I', 'VECTOR3I', 'VECTOR4I'))
                or isinstance(raw, (int, np.integer))
            ):
                if not np.isscalar(raw):
                    imgui.InputText(
                        widget_label,
                        str(raw),
                        imgui.ImGuiInputTextFlags_ReadOnly,
                    )
                    return
                cur = int(raw)
                changed, new_val = imgui.InputInt(widget_label, cur, 1, 10)
                if changed:
                    slot[0] = new_val
                return

            val = str(raw)
            imgui.InputText(widget_label, val, imgui.ImGuiInputTextFlags_ReadOnly)

        def _build_tree(paths: list[str]) -> dict:
            root: dict = {}
            for path in paths:
                node = root
                parts = [p for p in path.split('/') if p]
                for p in parts:
                    node = node.setdefault(p, {})
                node['__path__'] = path
            return root

        preferred_order = [
            'dt',
            'gravity',
            'cfl/enable',
            'integrator/type',
            'newton/max_iter',
            'newton/min_iter',
            'newton/use_adaptive_tol',
            'newton/velocity_tol',
            'newton/ccd_tol',
            'newton/transrate_tol',
            'newton/semi_implicit/enable',
            'newton/semi_implicit/beta_tol',
            'linear_system/tol_rate',
            'linear_system/solver',
            'linear_system/precond/mas/contact_aware',
            'line_search/max_iter',
            'line_search/report_energy',
            'contact/enable',
            'contact/friction/enable',
            'contact/constitution',
            'contact/d_hat',
            'contact/d_hat_relative',
            'contact/adaptive/min_kappa',
            'contact/adaptive/init_kappa',
            'contact/adaptive/max_kappa',
            'contact/eps_velocity',
            'collision_detection/method',
            'sanity_check/enable',
            'sanity_check/mode',
            'diff_sim/enable',
            'extras/debug/dump_surface',
            'extras/debug/dump_linear_system',
            'extras/debug/dump_linear_pcg',
            'extras/strict_mode/enable',
        ]
        order_map = {k: i for i, k in enumerate(preferred_order)}
        unknown_order = len(preferred_order) + 1

        def _node_min_order(node: dict) -> int:
            min_order = unknown_order
            path = node.get('__path__')
            if isinstance(path, str):
                min_order = min(min_order, order_map.get(path, unknown_order))
            for key, child in node.items():
                if key == '__path__':
                    continue
                min_order = min(min_order, _node_min_order(child))
            return min_order

        def _render_tree(node: dict) -> None:
            keys = [k for k in node.keys() if k != '__path__']
            keys.sort(key=lambda k: (_node_min_order(node[k]), k))
            for key in keys:
                child = node[key]
                has_children = any(k != '__path__' for k in child.keys())
                if has_children:
                    if imgui.TreeNode(key):
                        if '__path__' in child:
                            _show_scalar(child['__path__'], key)
                        _render_tree(child)
                        imgui.TreePop()
                else:
                    _show_scalar(child.get('__path__', key), key)

        cfg_json = cfg.to_json()
        if not isinstance(cfg_json, dict):
            imgui.TextUnformatted('Config is unavailable.')
            return

        paths = [k for k in cfg_json.keys() if isinstance(k, str)]
        paths.sort(key=lambda p: (order_map.get(p, unknown_order), p))
        _render_tree(_build_tree(paths))

    def _show_contact_tabular(self, imgui, ct) -> None:
        """Render editable contact tabular as ImGui controls."""
        n = ct.element_count()
        de = ct.default_element()
        elem_names = {de.id(): de.name() or 'default'}
        flags = imgui.ImGuiTableFlags_Borders | imgui.ImGuiTableFlags_RowBg
        imgui.TextUnformatted(f'Elements: {n}')

        if imgui.BeginTable('contact_elements_table', 2, flags):
            imgui.TableSetupColumn('ID')
            imgui.TableSetupColumn('Name')
            imgui.TableHeadersRow()
            for i in range(n):
                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.TextUnformatted(str(i))
                imgui.TableNextColumn()
                imgui.TextUnformatted(elem_names.get(i, f'element_{i}'))
            imgui.EndTable()

        dm = ct.default_model()
        fr = dm.friction_rate()
        res = dm.resistance()
        ena = dm.is_enabled()
        if imgui.BeginTable('contact_default_table', 4, flags):
            imgui.TableSetupColumn('Default')
            imgui.TableSetupColumn('Friction')
            imgui.TableSetupColumn('Resistance')
            imgui.TableSetupColumn('Enabled')
            imgui.TableHeadersRow()
            imgui.TableNextRow()
            imgui.TableNextColumn()
            imgui.TextUnformatted(elem_names.get(de.id(), 'default'))
            imgui.TableNextColumn()
            ch_f, new_fr = imgui.InputFloat('##def_friction', fr, 0.0, 0.0, '%.4f')
            imgui.TableNextColumn()
            ch_r, new_res = imgui.InputFloat('##def_resistance', res, 0.0, 0.0, '%.2e')
            imgui.TableNextColumn()
            ch_e, new_ena = imgui.Checkbox('##def_enabled', ena)
            if ch_f or ch_r or ch_e:
                ct.default_model(
                    new_fr if ch_f else fr,
                    new_res if ch_r else res,
                    new_ena if ch_e else ena,
                )
            imgui.EndTable()

        if n > 1 and imgui.BeginTable('contact_pairwise_table', 5, flags):
            imgui.TableSetupColumn('Left')
            imgui.TableSetupColumn('Right')
            imgui.TableSetupColumn('Friction')
            imgui.TableSetupColumn('Resistance')
            imgui.TableSetupColumn('Enabled')
            imgui.TableHeadersRow()
            for i in range(n):
                for j in range(i, n):
                    m = ct.at(i, j)
                    ni = elem_names.get(i, f'element_{i}')
                    nj = elem_names.get(j, f'element_{j}')
                    tag = f'##{i}_{j}'
                    fr = m.friction_rate()
                    res = m.resistance()
                    ena = m.is_enabled()

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(ni)
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(nj)
                    imgui.TableNextColumn()
                    ch_f, new_fr = imgui.InputFloat(
                        f'##friction{tag}', fr, 0.0, 0.0, '%.4f',
                    )
                    imgui.TableNextColumn()
                    ch_r, new_res = imgui.InputFloat(
                        f'##resistance{tag}', res, 0.0, 0.0, '%.2e',
                    )
                    imgui.TableNextColumn()
                    ch_e, new_ena = imgui.Checkbox(f'##enabled{tag}', ena)

                    if ch_f or ch_r or ch_e:
                        from uipc.core import ContactElement
                        L = ContactElement(i, '')
                        R = ContactElement(j, '')
                        ct.insert(
                            L, R,
                            new_fr if ch_f else fr,
                            new_res if ch_r else res,
                            new_ena if ch_e else ena,
                        )
            imgui.EndTable()

    def _show_animator_info(self, imgui) -> None:
        """Render read-only animator information in an ImGui panel."""

        def _show_animator_objects_table(items: list[tuple[int, str]]) -> None:
            imgui.TextUnformatted('animated_objects:')
            if len(items) == 0:
                imgui.TextUnformatted('  (none)')
                return
            flags = imgui.ImGuiTableFlags_Borders | imgui.ImGuiTableFlags_RowBg
            if imgui.BeginTable('animator_objects_table', 2, flags):
                imgui.TableSetupColumn('Object ID')
                imgui.TableSetupColumn('Object Name')
                imgui.TableHeadersRow()
                for oid, name in items:
                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(str(oid))
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(name)
                imgui.EndTable()

        try:
            animator = self.scene.animator()
            imgui.TextUnformatted(f'substep: {int(animator.substep())}')
            if hasattr(animator, 'animation_count'):
                count = int(animator.animation_count())
                imgui.TextUnformatted(f'animation_count: {count}')
            if hasattr(animator, 'animation_ids'):
                ids = [int(i) for i in animator.animation_ids()]
                table_data: list[tuple[int, str]] = []
                for oid in ids:
                    obj = self.scene.objects().find(oid)
                    if obj is None:
                        table_data.append((oid, '<missing>'))
                    else:
                        table_data.append((oid, obj.name()))
                _show_animator_objects_table(table_data)
        except Exception as exc:
            imgui.TextUnformatted(f'Animator unavailable: {exc}')
            return

        cfg = self.scene.config()
        dt_attr = cfg.find('dt')
        if dt_attr is not None:
            dt = float(dt_attr.view()[0])
            imgui.TextUnformatted(f'dt: {dt:.6g}')
