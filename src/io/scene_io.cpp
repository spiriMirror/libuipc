#include <uipc/io/scene_io.h>
#include <uipc/core/scene_factory.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <filesystem>
#include <fmt/printf.h>
#include <fstream>
#include <utility>
#include <uipc/backend/visitors/scene_visitor.h>
#include <uipc/builtin/attribute_name.h>
#include <uipc/builtin/geometry_type.h>
#include <uipc/geometry/simplicial_complex.h>
#include <uipc/geometry/simplicial_complex_slot.h>
#include <uipc/geometry/utils/extract_surface.h>
#include <uipc/geometry/utils/merge.h>
#include <uipc/io/simplicial_complex_io.h>


namespace uipc::core
{
namespace fs = std::filesystem;

namespace detail
{
    using MatchedSurfaceSlot = std::pair<IndexT, const geometry::SimplicialComplex*>;

    template <IndexT Dim = -1>  // Dim = -1, 0, 1, 2
    static void collect_geometry_slots_with_surf(span<S<geometry::GeometrySlot>> geos,
                                                 vector<MatchedSurfaceSlot>& out)
        requires(Dim == -1 || Dim == 0 || Dim == 1 || Dim == 2)
    {
        using namespace uipc::geometry;
        out.clear();
        if(out.capacity() < geos.size())
            out.reserve(geos.size());

        for(auto& geo : geos)
        {
            if(geo->geometry().type() == builtin::SimplicialComplex)
            {
                auto simplicial_complex =
                    dynamic_cast<const SimplicialComplex*>(&geo->geometry());

                UIPC_ASSERT_THROW(simplicial_complex, "type mismatch, why can it happen?");

                bool allow = false;

                if constexpr(Dim == -1)
                {
                    allow = true;
                }
                else if constexpr(Dim == 2)
                {
                    // allow tetrahedron and triangle mesh
                    allow = simplicial_complex->dim() >= 2;
                }
                else
                {
                    allow = simplicial_complex->dim() == Dim;
                }

                if(allow)
                {
                    switch(simplicial_complex->dim())
                    {
                        case 0:
                            if(simplicial_complex->vertices().find<IndexT>(builtin::is_surf))
                            {
                                out.emplace_back(geo->id(), simplicial_complex);
                            }
                            break;
                        case 1:
                            if(simplicial_complex->edges().find<IndexT>(builtin::is_surf))
                            {
                                out.emplace_back(geo->id(), simplicial_complex);
                            }
                            break;
                        case 2:
                        case 3:
                            if(simplicial_complex->triangles().find<IndexT>(builtin::is_surf))
                            {
                                out.emplace_back(geo->id(), simplicial_complex);
                            }
                            break;
                        default:
                            break;
                    }
                }
            }
        }
    }

    static void collect_geometry_slots_with_surf(span<S<geometry::GeometrySlot>> geos,
                                                 IndexT dim,
                                                 vector<MatchedSurfaceSlot>& out)
    {
        switch(dim)
        {
            case -1:
                collect_geometry_slots_with_surf<-1>(geos, out);
                break;
            case 0:
                collect_geometry_slots_with_surf<0>(geos, out);
                break;
            case 1:
                collect_geometry_slots_with_surf<1>(geos, out);
                break;
            case 2:
                collect_geometry_slots_with_surf<2>(geos, out);
                break;
            default:
                UIPC_ERROR_WITH_LOCATION("Unsupported input dimension {} (expected dim=-1/0/1/2).",
                                         dim);
                break;
        }
    }
}  // namespace detail


SceneIO::SceneIO(Scene& scene)
    : m_scene(scene)
{
}

void SceneIO::write_surface_obj(std::string_view filename)
{
    using namespace uipc::geometry;

    auto merged_surface = simplicial_surface();

    fs::path path = fs::absolute(fs::path{filename});

    fs::exists(path.parent_path()) || fs::create_directories(path.parent_path());

    SimplicialComplexIO io;
    io.write_obj(path.string(), merged_surface);

    auto abs_path = fs::absolute(path).string();
    logger::info("Scene surface with Faces({}), Edges({}), Vertices({}) written to {}",
                 merged_surface.triangles().size(),
                 merged_surface.edges().size(),
                 merged_surface.vertices().size(),
                 abs_path);
}

void SceneIO::write_surface(std::string_view filename)
{
    fs::path path = filename;
    auto     ext  = path.extension();
    if(ext == ".obj")
    {
        write_surface_obj(filename);
    }
    else
    {
        throw SceneIOError(fmt::format("Unsupported file format when writing {}.", filename));
    }
}

geometry::SimplicialComplex SceneIO::simplicial_surface(IndexT dim) const
{
    using namespace uipc::geometry;

    auto scene = backend::SceneVisitor{m_scene};
    auto geos  = scene.geometries();

    vector<detail::MatchedSurfaceSlot> matched;
    detail::collect_geometry_slots_with_surf(geos, dim, matched);

    vector<const geometry::SimplicialComplex*> simplicial_complex_has_surf;
    simplicial_complex_has_surf.reserve(matched.size());
    for(const auto& [id, sc] : matched)
    {
        simplicial_complex_has_surf.push_back(sc);
    }

    return extract_surface(simplicial_complex_has_surf);
}

void SceneIO::save(const Scene& scene, std::string_view filename)
{
    fs::path path{filename};
    path = fs::absolute(path);

    auto ext = path.extension();

    SceneFactory sf;
    auto         scene_json = sf.to_json(scene);

    if(ext == ".json")
    {
        fs::exists(path.parent_path()) || fs::create_directories(path.parent_path());
        std::ofstream file(path.string());
        if(file)
        {
            file << scene_json.dump(4);
        }
        else
        {
            throw SceneIOError(fmt::format("Failed to open file {} for writing.",
                                           path.string()));
        }
    }
    else if(ext == ".bson")
    {
        fs::exists(path.parent_path()) || fs::create_directories(path.parent_path());
        std::vector<std::uint8_t> v = Json::to_bson(scene_json);
        std::ofstream             file(path, std::ios::binary);
        if(file)
        {
            file.write(reinterpret_cast<const char*>(v.data()), v.size());
        }
        else
        {
            throw SceneIOError(fmt::format("Failed to open file {} for writing.",
                                           path.string()));
        }
    }
    else
    {
        throw SceneIOError(fmt::format("Unsupported file format when writing {}.", filename));
    }
}

void SceneIO::save(std::string_view filename) const
{
    save(m_scene, filename);
}

Scene SceneIO::load(std::string_view filename)
{
    fs::path path{filename};
    path = fs::absolute(path);

    auto ext = path.extension();

    SceneFactory sf;
    if(ext == ".json")
    {
        std::ifstream file(path.string());
        if(file)
        {
            Json scene_json;
            file >> scene_json;
            return sf.from_snapshot(sf.from_json(scene_json));
        }
        else
        {
            throw SceneIOError(fmt::format("Failed to open file {} for reading.",
                                           path.string()));
        }
    }
    else if(ext == ".bson")
    {
        std::ifstream file(path, std::ios::binary);
        if(file)
        {
            std::vector<std::uint8_t> v((std::istreambuf_iterator<char>(file)),
                                        std::istreambuf_iterator<char>());
            Json                      scene_json = Json::from_bson(v);
            return sf.from_snapshot(sf.from_json(scene_json));
        }
        else
        {
            throw SceneIOError(fmt::format("Failed to open file {} for reading.",
                                           path.string()));
        }
    }
    else
    {
        throw SceneIOError(fmt::format("Unsupported file format when loading {}.", filename));
    }

    return Scene{};
}

void SceneIO::commit(const SceneSnapshot& last, std::string_view filename)
{
    fs::path path{filename};
    path = fs::absolute(path);

    auto ext = path.extension();

    Json commit_json = commit_to_json(last);

    if(ext == ".json")
    {
        fs::exists(path.parent_path()) || fs::create_directories(path.parent_path());
        std::ofstream file(path.string());
        if(file)
        {
            file << commit_json.dump(4);
        }
        else
        {
            throw SceneIOError(fmt::format("Failed to open file {} for writing.",
                                           path.string()));
        }
    }
    else if(ext == ".bson")
    {
        fs::exists(path.parent_path()) || fs::create_directories(path.parent_path());
        std::vector<std::uint8_t> v = Json::to_bson(commit_json);
        std::ofstream             file(path, std::ios::binary);
        if(file)
        {
            file.write(reinterpret_cast<const char*>(v.data()), v.size());
        }
        else
        {
            throw SceneIOError(fmt::format("Failed to open file {} for writing.",
                                           path.string()));
        }
    }
    else
    {
        throw SceneIOError(fmt::format("Unsupported file format when writing {}.", filename));
    }
}

void SceneIO::update(std::string_view filename)
{
    fs::path path{filename};
    path = fs::absolute(path);

    auto ext = path.extension();

    Json commit_json;

    if(ext == ".json")
    {
        std::ifstream file(path.string());
        if(file)
        {
            file >> commit_json;
        }
        else
        {
            throw SceneIOError(fmt::format("Failed to open file {} for reading.",
                                           path.string()));
        }
    }
    else if(ext == ".bson")
    {
        std::ifstream file(path, std::ios::binary);
        if(file)
        {
            std::vector<std::uint8_t> v((std::istreambuf_iterator<char>(file)),
                                        std::istreambuf_iterator<char>());
            commit_json = Json::from_bson(v);
        }
        else
        {
            throw SceneIOError(fmt::format("Failed to open file {} for reading.",
                                           path.string()));
        }
    }
    else
    {
        throw SceneIOError(fmt::format("Unsupported file format when loading {}.", filename));
    }

    update_from_json(commit_json);
}

Json SceneIO::to_json() const
{
    SceneFactory sf;
    return sf.to_json(m_scene);
}

Scene SceneIO::from_json(const Json& json)
{
    SceneFactory sf;
    return sf.from_snapshot(sf.from_json(json));
}

Json SceneIO::commit_to_json(const SceneSnapshot& reference) const
{
    SceneFactory        sf;
    SceneSnapshotCommit commit = m_scene - reference;
    return sf.commit_to_json(commit);
}

void SceneIO::update_from_json(const Json& json)
{
    SceneFactory sf;
    auto         commit = sf.commit_from_json(json);

    if(!commit.is_valid())
    {
        UIPC_WARN_WITH_LOCATION("Invalid commit file, no update to scene");
        return;
    }

    m_scene.update_from(commit);
}

class SceneSurfaceCache::Impl
{
  public:
    struct SlotStamp
    {
        const geometry::IAttributeSlot* slot = nullptr;
        geometry::TimePoint             ts{};

        bool operator==(const SlotStamp& o) const noexcept
        {
            return slot == o.slot && ts == o.ts;
        }

        static SlotStamp capture(const geometry::IAttributeSlot* s) noexcept
        {
            return s ? SlotStamp{s, s->last_modified()} : SlotStamp{};
        }

        template <typename T>
        static SlotStamp capture(const S<const T>& s) noexcept
        {
            return capture(static_cast<const geometry::IAttributeSlot*>(s.get()));
        }
    };

    struct GeoEntry
    {
        IndexT                    geo_id         = -1;
        const geometry::Geometry* geo_ptr        = nullptr;
        IndexT                    sc_dim         = -1;
        SizeT                     instance_count = 0;
        SizeT                     vertex_count   = 0;
        SizeT                     edge_count     = 0;
        SizeT                     tri_count      = 0;
        SlotStamp                 v_is_surf;
        SlotStamp                 e_is_surf;
        SlotStamp                 e_topo;
        SlotStamp                 f_is_surf;
        SlotStamp                 f_topo;
        SlotStamp                 f_orient;
        SlotStamp                 thickness;
        SlotStamp                 pos;
        SlotStamp                 trans;
        SizeT                     dst_offset   = 0;
        SizeT                     surf_v_count = 0;
        vector<SizeT> surf_v_indices;  // non-empty only when sc_dim == 3
    };

    Scene&                             m_scene;
    IndexT                             m_dim   = 2;
    bool                               m_valid = false;
    S<geometry::SimplicialComplex>     m_surface;
    S<vector<Vector3>>                 m_positions;
    vector<GeoEntry>                   m_entries;
    vector<detail::MatchedSurfaceSlot> m_matching;

    Impl(Scene& scene, IndexT dim)
        : m_scene(scene)
        , m_dim(dim)
        , m_surface(uipc::make_shared<geometry::SimplicialComplex>())
        , m_positions(uipc::make_shared<vector<Vector3>>())
    {
        UIPC_ASSERT_THROW(dim == -1 || dim == 0 || dim == 1 || dim == 2,
                          "Unsupported input dimension {} (expected dim=-1/0/1/2).",
                          dim);
    }

    static bool topology_matches(const GeoEntry&                    e,
                                 IndexT                             geo_id,
                                 const geometry::SimplicialComplex* sc) noexcept
    {
        const IndexT sc_dim = sc->dim();
        if(e.geo_id != geo_id || e.geo_ptr != static_cast<const geometry::Geometry*>(sc)
           || e.sc_dim != sc_dim || e.instance_count != sc->instances().size()
           || e.vertex_count != sc->vertices().size())
        {
            return false;
        }

        const SizeT edge_count = sc_dim >= 1 ? sc->edges().size() : 0;
        const SizeT tri_count  = sc_dim >= 2 ? sc->triangles().size() : 0;
        if(e.edge_count != edge_count || e.tri_count != tri_count)
            return false;

        if(!(e.v_is_surf == SlotStamp::capture(sc->vertices().find<IndexT>(builtin::is_surf))))
            return false;

        if(sc_dim >= 1)
        {
            if(!(e.e_is_surf == SlotStamp::capture(sc->edges().find<IndexT>(builtin::is_surf)))
               || !(e.e_topo == SlotStamp::capture(sc->edges().find<Vector2i>(builtin::topo))))
                return false;
        }
        if(sc_dim >= 2)
        {
            if(!(e.f_is_surf == SlotStamp::capture(sc->triangles().find<IndexT>(builtin::is_surf)))
               || !(e.f_topo == SlotStamp::capture(sc->triangles().find<Vector3i>(builtin::topo)))
               || !(e.f_orient == SlotStamp::capture(sc->triangles().find<IndexT>(builtin::orient))))
                return false;
        }
        if(!(e.thickness == SlotStamp::capture(sc->vertices().find<Float>(builtin::thickness))))
            return false;
        return true;
    }

    void rebuild()
    {
        using namespace uipc::geometry;

        m_surface = uipc::make_shared<SimplicialComplex>(
            SceneIO{m_scene}.simplicial_surface(m_dim));

        m_entries.clear();
        m_entries.reserve(m_matching.size());

        SizeT dst_offset = 0;
        for(const auto& [geo_id, sc] : m_matching)
        {
            GeoEntry     e;
            const IndexT sc_dim = sc->dim();
            e.geo_id            = geo_id;
            e.geo_ptr           = static_cast<const Geometry*>(sc);
            e.sc_dim            = sc_dim;
            e.instance_count    = sc->instances().size();
            e.vertex_count      = sc->vertices().size();
            e.edge_count        = sc_dim >= 1 ? sc->edges().size() : 0;
            e.tri_count         = sc_dim >= 2 ? sc->triangles().size() : 0;
            e.v_is_surf =
                SlotStamp::capture(sc->vertices().find<IndexT>(builtin::is_surf));
            if(sc_dim >= 1)
            {
                e.e_is_surf =
                    SlotStamp::capture(sc->edges().find<IndexT>(builtin::is_surf));
                e.e_topo = SlotStamp::capture(sc->edges().find<Vector2i>(builtin::topo));
            }
            if(sc_dim >= 2)
            {
                e.f_is_surf =
                    SlotStamp::capture(sc->triangles().find<IndexT>(builtin::is_surf));
                e.f_topo =
                    SlotStamp::capture(sc->triangles().find<Vector3i>(builtin::topo));
                e.f_orient =
                    SlotStamp::capture(sc->triangles().find<IndexT>(builtin::orient));
            }
            e.thickness =
                SlotStamp::capture(sc->vertices().find<Float>(builtin::thickness));
            e.pos   = SlotStamp::capture(&sc->positions());
            e.trans = SlotStamp::capture(&sc->transforms());

            if(sc_dim == 3)
            {
                auto v_is_surf_view =
                    sc->vertices().find<IndexT>(builtin::is_surf)->view();
                e.surf_v_indices.reserve(v_is_surf_view.size());
                for(SizeT v = 0; v < v_is_surf_view.size(); ++v)
                {
                    if(v_is_surf_view[v])
                        e.surf_v_indices.push_back(v);
                }
                e.surf_v_count = e.surf_v_indices.size();
            }
            else
            {
                e.surf_v_count = e.vertex_count;
            }

            e.dst_offset = dst_offset;
            dst_offset += e.instance_count * e.surf_v_count;
            m_entries.push_back(std::move(e));
        }

        UIPC_ASSERT(dst_offset == m_surface->vertices().size(),
                    "SceneSurfaceCache vertex layout mismatch: cached {} vs extracted {}",
                    dst_offset,
                    m_surface->vertices().size());

        auto pos_view = m_surface->positions().view();
        if(!m_positions || m_positions.use_count() > 1
           || m_positions->capacity() < pos_view.size())
        {
            m_positions =
                uipc::make_shared<vector<Vector3>>(pos_view.begin(), pos_view.end());
        }
        else
        {
            m_positions->assign(pos_view.begin(), pos_view.end());
        }
        m_valid = true;
    }

    UpdateStatus update()
    {
        auto scene = backend::SceneVisitor{m_scene};
        auto geos  = scene.geometries();
        detail::collect_geometry_slots_with_surf(geos, m_dim, m_matching);

        bool topo_changed = !m_valid || (m_matching.size() != m_entries.size());
        if(!topo_changed)
        {
            for(SizeT i = 0; i < m_matching.size(); ++i)
            {
                if(!topology_matches(
                       m_entries[i], m_matching[i].first, m_matching[i].second))
                {
                    topo_changed = true;
                    break;
                }
            }
        }

        if(topo_changed)
        {
            rebuild();
            return UpdateStatus::TopologyRebuilt;
        }

        bool any_updated = false;
        for(SizeT i = 0; i < m_entries.size(); ++i)
        {
            auto&       e     = m_entries[i];
            const auto* sc    = m_matching[i].second;
            const auto  pos   = SlotStamp::capture(&sc->positions());
            const auto  trans = SlotStamp::capture(&sc->transforms());

            if(pos == e.pos && trans == e.trans)
                continue;

            e.pos       = pos;
            e.trans     = trans;
            any_updated = true;

            if(e.instance_count == 0 || e.surf_v_count == 0)
                continue;

            auto src_pos   = sc->positions().view();
            auto src_trans = sc->transforms().view();

            for(SizeT inst = 0; inst < e.instance_count; ++inst)
            {
                Vector3* dst = m_positions->data() + e.dst_offset + inst * e.surf_v_count;
                const Matrix4x4& T = src_trans[inst];
                if(T.isIdentity())
                {
                    if(e.surf_v_indices.empty())
                    {
                        std::copy_n(src_pos.data(), e.surf_v_count, dst);
                    }
                    else
                    {
                        const SizeT* idx = e.surf_v_indices.data();
                        for(SizeT k = 0; k < e.surf_v_count; ++k)
                            dst[k] = src_pos[idx[k]];
                    }
                }
                else
                {
                    const Transform tf{T};
                    if(e.surf_v_indices.empty())
                    {
                        for(SizeT k = 0; k < e.surf_v_count; ++k)
                            dst[k] = tf * src_pos[k];
                    }
                    else
                    {
                        const SizeT* idx = e.surf_v_indices.data();
                        for(SizeT k = 0; k < e.surf_v_count; ++k)
                            dst[k] = tf * src_pos[idx[k]];
                    }
                }
            }
        }

        return any_updated ? UpdateStatus::PositionsUpdated : UpdateStatus::Unchanged;
    }
};

SceneSurfaceCache::SceneSurfaceCache(Scene& scene, IndexT dim)
    : m_impl(uipc::make_unique<Impl>(scene, dim))
{
}

SceneSurfaceCache::~SceneSurfaceCache() = default;

SceneSurfaceCache::SceneSurfaceCache(SceneSurfaceCache&&) noexcept = default;

SceneSurfaceCache& SceneSurfaceCache::operator=(SceneSurfaceCache&&) noexcept = default;

SceneSurfaceCache::UpdateStatus SceneSurfaceCache::update()
{
    return m_impl->update();
}

void SceneSurfaceCache::invalidate() noexcept
{
    m_impl->m_valid = false;
}

const geometry::SimplicialComplex& SceneSurfaceCache::surface() const noexcept
{
    return *m_impl->m_surface;
}

S<geometry::SimplicialComplex> SceneSurfaceCache::surface_shared() const noexcept
{
    return m_impl->m_surface;
}

span<const Vector3> SceneSurfaceCache::positions() const noexcept
{
    return *m_impl->m_positions;
}

S<const vector<Vector3>> SceneSurfaceCache::positions_buffer() const noexcept
{
    return m_impl->m_positions;
}

IndexT SceneSurfaceCache::dim() const noexcept
{
    return m_impl->m_dim;
}
}  // namespace uipc::core
