#pragma once
#include <uipc/core/contact_tabular.h>
#include <uipc/core/constitution_tabular.h>
#include <uipc/core/subscene_tabular.h>
#include <uipc/core/object.h>
#include <uipc/core/object_collection.h>
#include <uipc/core/animator.h>
#include <uipc/core/diff_sim.h>
#include <uipc/core/sanity_checker.h>
#include <uipc/core/internal/world.h>
#include <uipc/geometry/attribute_collection.h>

namespace uipc::core
{
class SceneSnapshotCommit;
}

namespace uipc::core::internal
{
class World;

class UIPC_CORE_API Scene : public std::enable_shared_from_this<Scene>
{
    friend class core::Scene;
    friend class backend::AnimatorVisitor;

  public:
    Scene(const geometry::AttributeCollection& config) noexcept;

    ~Scene();

    // Lifecycle

    void init(internal::World& world);
    void begin_pending() noexcept;
    void solve_pending();


    // IO

    void update_from(const SceneSnapshotCommit& commit);

    // Getter & Setter

    auto& config() const noexcept { return m_config; }
    auto& config() noexcept { return m_config; }
    Float dt() const;
    bool  is_started() const noexcept { return m_started; }
    bool  is_pending() const noexcept { return m_pending; }
    void  check_animation_mutation() const;
    auto& contact_tabular() const noexcept { return m_contact_tabular; }
    auto& contact_tabular() noexcept { return m_contact_tabular; }
    auto& subscene_tabular() const noexcept { return m_subscene_tabular; }
    auto& subscene_tabular() noexcept { return m_subscene_tabular; }
    auto& constitution_tabular() const noexcept
    {
        return m_constitution_tabular;
    }
    auto& constitution_tabular() noexcept { return m_constitution_tabular; }
    auto& animator() const noexcept { return m_animator; }
    auto& animator() noexcept { return m_animator; }
    auto& diff_sim() const noexcept { return m_diff_sim; }
    auto& diff_sim() noexcept { return m_diff_sim; }
    auto  world() noexcept { return m_world.lock(); }
    auto& objects() const noexcept { return m_objects; }
    auto& objects() noexcept { return m_objects; }
    const auto& live_objects() const noexcept { return m_objects.objects(); }
    auto&       geometries() const noexcept { return m_geometries; }
    auto&       geometries() noexcept { return m_geometries; }
    auto&       rest_geometries() const noexcept { return m_rest_geometries; }
    auto&       rest_geometries() noexcept { return m_rest_geometries; }


  private:
    geometry::AttributeCollection m_config;
    ContactTabular                m_contact_tabular;
    SubsceneTabular               m_subscene_tabular;
    ConstitutionTabular           m_constitution_tabular;
    ObjectCollection              m_objects;
    Animator                      m_animator;
    DiffSim                       m_diff_sim;


    geometry::GeometryCollection m_geometries;
    geometry::GeometryCollection m_rest_geometries;

    bool               m_started             = false;
    bool               m_pending             = false;
    bool               m_updating_animations = false;
    W<internal::World> m_world;
};
}  // namespace uipc::core::internal
