#include <pyuipc/core/animator.h>
#include <uipc/core/animator.h>
#include <pybind11/stl.h>

namespace pyuipc::core
{
using namespace uipc::core;
namespace
{
    // UpdateInfo refers to the stack frame of Animation::update. Preserve
    // ownership of the objects and copy the per-call values for Python.
    struct CallbackInfo
    {
        S<Object>                                    object;
        std::vector<S<uipc::geometry::GeometrySlot>> slots;
        std::vector<S<uipc::geometry::GeometrySlot>> rest_slots;
        SizeT                                        frame;
        Float                                        dt;
        Animation::UpdateHint                        hint;

        CallbackInfo(S<Object> obj, Animation::UpdateInfo& info)
            : object(std::move(obj))
            , slots(info.geo_slots().begin(), info.geo_slots().end())
            , rest_slots(info.rest_geo_slots().begin(), info.rest_geo_slots().end())
            , frame(info.frame())
            , dt(info.dt())
            , hint(info.hint())
        {
        }
    };

    // The strong callback references live in a GC-visible Python dictionary.
    // Native animations only hold a weak reference to their Python wrapper.
    auto callback_owner(Animator& self, IndexT id)
    {
        auto wrapper = py::cast(&self, py::return_value_policy::reference);
        return std::shared_ptr<py::weakref>(
            new py::weakref(wrapper),
            [id](py::weakref* ref)
            {
                if(!Py_IsInitialized())
                    return;
                py::gil_scoped_acquire acquire;
                try
                {
                    auto animator = (*ref)();
                    if(!animator.is_none())
                        animator.attr("_callbacks").attr("pop")(id, py::none());
                }
                catch(py::error_already_set& error)
                {
                    error.discard_as_unraisable("Animator callback cleanup");
                }
                delete ref;
            });
    }
}  // namespace

PyAnimator::PyAnimator(py::module& m)
{
    auto class_Animation =
        py::class_<Animation>(m, "Animation", R"(Animation class for managing object animations.)");
    auto class_UpdateHint = py::class_<Animation::UpdateHint>(
        class_Animation, "UpdateHint", R"(Update hint enumeration for animation updates.)");

    auto class_UpdateInfo = py::class_<CallbackInfo>(
        class_Animation, "UpdateInfo", R"(Update information passed to animation callbacks.)");

    class_UpdateInfo
        .def(
            "object",
            [](const CallbackInfo& self) { return self.object; },
            R"(Get the object being animated.
Returns:
    Object: Reference to the object.)")
        .def(
            "geo_slots",
            [](const CallbackInfo& self) { return py::cast(self.slots); },
            R"(Get the geometry slots.
Returns:
    list: List of geometry slots.)")
        .def(
            "rest_geo_slots",
            [](const CallbackInfo& self) { return py::cast(self.rest_slots); },
            R"(Get the rest geometry slots.
Returns:
    list: List of rest geometry slots.)")
        .def(
            "frame",
            [](const CallbackInfo& self) { return self.frame; },
            R"(Get the current frame number.
Returns:
    int: Current frame number.)")
        .def(
            "hint",
            [](CallbackInfo& self) -> Animation::UpdateHint&
            { return self.hint; },
            py::return_value_policy::reference_internal,
            R"(Get the update hint.
Returns:
    UpdateHint: Update hint value.)")
        .def(
            "dt",
            [](const CallbackInfo& self) { return self.dt; },
            R"(Get the time step.
Returns:
    float: Time step (delta time).)");

    auto class_Animator = py::class_<Animator, S<Animator>>(
        m, "Animator", py::dynamic_attr(), R"(Animator class for managing object animations in a scene.)");
    class_Animator.def(
        "insert",
        [](Animator& self, Object& obj, py::function callable)
        {
            if(!py::isinstance<py::function>(callable))
            {
                throw py::type_error("The second argument must be a callable");
            }
            const auto id = obj.id();
            if(self.has_animation(id))
                throw py::value_error("Object already has an animation");
            auto owner = callback_owner(self, id);
            (*owner)().attr("_callbacks")[py::int_(id)] =
                py::make_tuple(py::cast(&obj, py::return_value_policy::reference), callable);
            self.insert(
                obj,
                [owner = std::move(owner), id](Animation::UpdateInfo& info)
                {
                    py::gil_scoped_acquire acquire;
                    try
                    {
                        auto animator = (*owner)();
                        if(animator.is_none())
                            return;
                        auto entry =
                            animator.attr("_callbacks")[py::int_(id)].cast<py::tuple>();
                        auto snapshot =
                            py::cast(CallbackInfo(entry[0].cast<S<Object>>(), info));
                        entry[1](snapshot);
                        info.hint() = snapshot.cast<CallbackInfo&>().hint;
                    }
                    catch(const std::exception& e)
                    {
                        logger::error("Python Animation Script Error in Object [{}]({}):\n{}",
                                      info.object().name(),
                                      info.object().id(),
                                      e.what());
                    }
                });
        },
        py::arg("object"),
        py::arg("callable"),
        R"(Insert an animation callback for an object.
Args:
    object: Object to animate.
    callable: Python function that takes an UpdateInfo argument and updates the object.)");
    class_Animator.def("erase",
                       &Animator::erase,
                       py::arg("object"),
                       R"(Remove animation callback for an object.
Args:
    object: Object to remove animation from.)");

    class_Animator.def(
        "substep",
        [](Animator& self, SizeT substep) { self.substep(substep); },
        py::arg("substep"),
        R"(Set the substep count.
Args:
    substep: Number of substeps per frame.)");

    class_Animator.def(
        "substep",
        [](Animator& self) { return self.substep(); },
        R"(Get the substep count.
Returns:
    int: Number of substeps per frame.)");

    class_Animator.def("animation_count",
                       &Animator::animation_count,
                       R"(Get the number of animated objects.
Returns:
    int: Number of objects that currently have animation callbacks.)");

    class_Animator.def("has_animation",
                       &Animator::has_animation,
                       py::arg("object_id"),
                       R"(Check whether an object has a registered animation callback.
Args:
    object_id: Object id to query.
Returns:
    bool: True if the object is animated, False otherwise.)");

    class_Animator.def("animation_ids",
                       &Animator::animation_ids,
                       R"(Get sorted object ids that have registered animation callbacks.
Returns:
    list[int]: Animated object ids.)");

    class_Animator.def(
        "__repr__",
        [](const Animator& self) { return fmt::format("{}", self); },
        R"(String representation of the animator.
Returns:
    str: Formatted animator summary.)");
}
}  // namespace pyuipc::core
