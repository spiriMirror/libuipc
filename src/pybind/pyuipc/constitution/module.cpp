#include <pyuipc/constitution/module.h>
#include <pyuipc/constitution/empty.h>
#include <pyuipc/constitution/constitution.h>
#include <pyuipc/constitution/elastic_moduli.h>
#include <pyuipc/constitution/finite_element_constitution.h>
#include <pyuipc/constitution/particle.h>
#include <pyuipc/constitution/hookean_spring.h>
#include <pyuipc/constitution/neo_hookean_shell.h>
#include <pyuipc/constitution/linear_elastic_shell.h>
#include <pyuipc/constitution/strain_limiting_baraff_witkin.h>
#include <pyuipc/constitution/stable_neo_hookean.h>
#include <pyuipc/constitution/affine_body_constitution.h>
#include <pyuipc/constitution/affine_body_shell.h>
#include <pyuipc/constitution/affine_body_rod.h>
#include <pyuipc/constitution/constraint.h>
#include <pyuipc/constitution/soft_position_constraint.h>
#include <pyuipc/constitution/finite_element_extra_constitution.h>
#include <pyuipc/constitution/inter_affine_body_extra_constitution.h>
#include <pyuipc/constitution/kirchhoff_rod_bending.h>
#include <pyuipc/constitution/soft_transform_constraint.h>
#include <pyuipc/constitution/discrete_shell_bending.h>
#include <pyuipc/constitution/strain_plastic_discrete_shell_bending.h>
#include <pyuipc/constitution/stress_plastic_discrete_shell_bending.h>
#include <pyuipc/constitution/arap.h>
#include <pyuipc/constitution/inter_affine_body_constitution.h>
#include <pyuipc/constitution/affine_body_revolute_joint.h>
#include <pyuipc/constitution/affine_body_prismatic_joint.h>
#include <pyuipc/constitution/affine_body_fixed_joint.h>
#include <pyuipc/constitution/affine_body_spherical_joint.h>
#include <pyuipc/constitution/affine_body_driving_revolute_joint.h>
#include <pyuipc/constitution/affine_body_driving_prismatic_joint.h>
#include <pyuipc/constitution/affine_body_revolute_joint_limit.h>
#include <pyuipc/constitution/affine_body_prismatic_joint_limit.h>
#include <pyuipc/constitution/inter_primitive_constitution.h>
#include <pyuipc/constitution/soft_vertex_stitch.h>
#include <pyuipc/constitution/soft_vertex_edge_stitch.h>
#include <pyuipc/constitution/soft_vertex_triangle_stitch.h>
#include <pyuipc/constitution/affine_body_external_force.h>
#include <pyuipc/constitution/affine_body_prismatic_joint_external_force.h>
#include <pyuipc/constitution/affine_body_revolute_joint_external_force.h>
#include <pyuipc/constitution/finite_element_external_force.h>
#include <pyuipc/constitution/external_articulation_constraint.h>

namespace pyuipc::constitution
{
PyModule::PyModule(py::module& m)
{
    // PyConstitution is exported early in main module
    PyConstraint{m};
    PyElasticModuli{m};

    // Affine Body Constitutions
    PyAffineBodyConstitution{m};
    PyAffineBodyShell{m};
    PyAffineBodyRod{m};
    PyInterAffineBodyConstitution{m};
    PyInterAffineBodyExtraConstitution{m};
    PyAffineBodyRevoluteJoint{m};
    PyAffineBodyPrismaticJoint{m};
    PyAffineBodyFixedJoint{m};
    PyAffineBodySphericalJoint{m};
    PyAffineBodyDrivingRevoluteJoint{m};
    PyAffineBodyDrivingPrismaticJoint{m};
    PyAffineBodyRevoluteJointLimit{m};
    PyAffineBodyPrismaticJointLimit{m};
    PyAffineBodyExternalForce{m};
    PyAffineBodyPrismaticJointExternalForce{m};
    PyAffineBodyRevoluteJointExternalForce{m};

    // Finite Element Constitutions
    PyFiniteElementConstitution{m};
    PyEmpty{m};
    PyParticle{m};
    PyHookeanSpring{m};
    PyNeoHookeanShell{m};
    PyLinearElasticShell{m};
    PyStrainLimitingBaraffWitkinShell{m};
    PyStableNeoHookean{m};
    PyARAP{m};

    // Finite Extra Constitutions
    PyFiniteElementExtraConstitution{m};
    PyKirchhoffRodBending{m};
    PyDiscreteShellBending{m};
    PyStrainPlasticDiscreteShellBending{m};
    PyStressPlasticDiscreteShellBending{m};

    // Inter Primitive Constitutions
    PyInterPrimitiveConstitution{m};
    PySoftVertexStitch{m};
    PySoftVertexEdgeStitch{m};
    PySoftVertexTriangleStitch{m};

    // Finite Element External Force
    PyFiniteElementExternalForce{m};

    // Constraints
    PySoftPositionConstraint{m};
    PySoftTransformConstraint{m};
    PyExternalArticulationConstraint{m};
}
}  // namespace pyuipc::constitution
