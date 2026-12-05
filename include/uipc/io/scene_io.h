#pragma once
#include <uipc/common/smart_pointer.h>
#include <uipc/core/scene.h>
#include <uipc/common/exception.h>
#include <uipc/geometry/simplicial_complex.h>

namespace uipc::core
{
class UIPC_IO_API SceneIO
{
  public:
    SceneIO(Scene& scene);

    /**
     * @brief Write the surface of the scene to a file.
     * Supported formats:
     * - .obj
     */
    void write_surface(std::string_view filename);

    /**
     * @brief Get the surface of the scene in the form of a simplicial complex allow
     * to specify the dimension of the surface.
     * -  0: point cloud
     * -  1: line mesh
     * -  2: triangle mesh
     * - -1: all dimensions
     * \param dim
     * \return 
     */
    geometry::SimplicialComplex simplicial_surface(IndexT dim = -1) const;

    /**
     * @brief Load a scene from a file.
     * 
     * Supported formats:
     * - .json
     * - .bson
     * 
     * @param filename
     * @return 
     */
    static Scene load(std::string_view filename);

    /**
     * @brief Save the scene to a file.
     * 
     * Supported formats:
     * - .json
     * - .bson
     * 
     * @param scene
     * @param filename
     */
    static void save(const Scene& scene, std::string_view filename);

    /**
     * @brief Save the scene to a file.
     * 
     * Supported formats:
     * - .json
     * - .bson
     * 
     * @param filename
     */
    void save(std::string_view filename) const;

    /**
     * @brief Commit the scene's update to a file.
     * 
     * Supported formats:
     * - .json
     * - .bson
     * 
     * @param reference
     * @param filename
     */
    void commit(const SceneSnapshot& reference, std::string_view filename);

    /**
     * @brief Update the scene from a SnapshotCommit file.
     * 
     * Supported formats:
     * * - .json
     * - .bson
     * 
     * @param filename
     */
    void update(std::string_view filename);

    /**
     * @brief Convert the scene to a json object.
     * 
     * @return 
     */
    Json to_json() const;

    /**
     * @brief Convert a json object to a scene.
     * 
     * @param json
     * @return 
     */
    static Scene from_json(const Json& json);

    /**
     * @brief Commit the scene's update to a json object.
     * 
     * Supported formats:
     * - .json
     * - .bson
     * 
     * @param reference
     * @param filename
     */
    Json commit_to_json(const SceneSnapshot& reference) const;

    /**
     * @brief Update the scene from a scene commit json object.
     * 
     * Supported formats:
     * * - .json
     * - .bson
     * 
     * @param filename
     */
    void update_from_json(const Json& json);

  private:
    Scene& m_scene;
    void   write_surface_obj(std::string_view filename);
};

class UIPC_IO_API SceneSurfaceCache
{
    class Impl;

  public:
    enum class UpdateStatus : IndexT
    {
        Unchanged        = 0,
        PositionsUpdated = 1,
        TopologyRebuilt  = 2,
    };

    SceneSurfaceCache(Scene& scene, IndexT dim = 2);
    ~SceneSurfaceCache();
    SceneSurfaceCache(SceneSurfaceCache&&) noexcept;
    SceneSurfaceCache& operator=(SceneSurfaceCache&&) noexcept;
    SceneSurfaceCache(const SceneSurfaceCache&)            = delete;
    SceneSurfaceCache& operator=(const SceneSurfaceCache&) = delete;

    /**
     * @brief Synchronize cached surface positions and topology with the scene.
     *
     * Tracks geometry slot identity, instance/vertex/edge/triangle counts, and
     * attribute modification timestamps (topo, is_surf, thickness). When
     * topology is unchanged, only geometries with modified positions or
     * transforms are re-gathered into the contiguous position buffer. When
     * topology changes, the merged surface is rebuilt cleanly.
     */
    UpdateStatus update();

    /**
     * @brief Force a full surface and cache rebuild on the next update().
     */
    void invalidate() noexcept;

    /**
     * @brief Merged surface mesh from the latest topology rebuild.
     */
    [[nodiscard]] const geometry::SimplicialComplex& surface() const noexcept;
    [[nodiscard]] S<geometry::SimplicialComplex> surface_shared() const noexcept;

    /**
     * @brief Contiguous world-space surface vertex positions kept up to date by update().
     */
    [[nodiscard]] span<const Vector3>      positions() const noexcept;
    [[nodiscard]] S<const vector<Vector3>> positions_buffer() const noexcept;

    /**
     * @brief Target simplex dimension (-1, 0, 1, or 2).
     */
    [[nodiscard]] IndexT dim() const noexcept;

  private:
    U<Impl> m_impl;
};

class UIPC_IO_API SceneIOError : public Exception
{
  public:
    using Exception::Exception;
};
}  // namespace uipc::core
