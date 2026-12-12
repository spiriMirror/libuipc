#include <uipc/core/scene_factory.h>
#include <uipc/builtin/factory_keyword.h>
#include <uipc/geometry/geometry_atlas.h>
#include <uipc/common/macro.h>
#include <uipc/backend/visitors/scene_visitor.h>
#include <uipc/geometry/geometry_commit.h>
#include <uipc/geometry/geometry_factory.h>
#include <uipc/core/internal/scene.h>
#include <algorithm>
#include <string_view>

namespace uipc::core
{
// A Json representation of a Scene may look like this:
//
//  {
//      __meta__:
//      {
//          type:"Scene"
//          kind:"init"/"commit"
//      },
//      __data__:
//      {
//          contact_tabular:
//          {
//              elements:{}
//          }
//
//          constitution_tabular:
//          {
//              elements:{}
//          }
//
//          objects:
//          [
//              OBJECT Json
//          ]
//
//          geometry_atlas:
//          {
//              ATLAS Json
//          }
//     }
//  }

class SceneFactory::Impl
{
  public:
    using GeometryAtlas       = uipc::geometry::GeometryAtlas;
    using GeometryAtlasCommit = uipc::geometry::GeometryAtlasCommit;

    void build_geometry_atlas_from_scene_snapshot(const SceneSnapshot& snapshot,
                                                  Json&                data,
                                                  GeometryAtlas&       ga)
    {
        // geometries
        {
            auto setup = [&](Json& slots_json,
                             const unordered_map<IndexT, S<geometry::Geometry>>& geos)
            {
                slots_json = Json::array();
                for(auto& [id, geo] : geos)
                {
                    Json slot_json     = Json::object();
                    slot_json["id"]    = id;
                    slot_json["index"] = ga.create(*geo);
                    slots_json.push_back(slot_json);
                }
            };

            // geometry slots
            auto& geo_slots_json = data["geometry_slots"];
            setup(geo_slots_json, snapshot.m_geometries);

            // rest geometry slots
            auto& rest_geo_slots_json = data["rest_geometry_slots"];
            setup(rest_geo_slots_json, snapshot.m_rest_geometries);
        }

        // contact models
        {
            ga.create("config", *snapshot.m_config);
            ga.create("contact_models", *snapshot.m_contact_models);
            ga.create("subscene_models", *snapshot.m_subscene_models);
        }

        data["geometry_atlas"] = ga.to_json();
    }

    Json to_json(const SceneSnapshot& snapshot)
    {
        Json          j = Json::object();
        GeometryAtlas ga;

        auto& meta = j[builtin::__meta__];
        {
            meta["type"] = UIPC_TO_STRING(SceneSnapshot);
        }
        auto& data = j[builtin::__data__];
        {
            // contact_tabular
            auto& contact_tabular               = data["contact_tabular"];
            contact_tabular["contact_elements"] = snapshot.m_contact_elements;
            contact_tabular["default_model_user_set"] = snapshot.m_contact_default_model_user_set;

            // subscene_tabular
            auto& subscene_tabular = data["subscene_tabular"];
            subscene_tabular["subscene_elements"] = snapshot.m_subscene_elements;

            // constitution_tabular
            // don't need to store constitution tabular
            // this will be recovered from geometries

            // objects
            auto& objects_json = data["object_collection"];
            uipc::core::to_json(objects_json, snapshot.m_object_collection);

            // - geometry slots
            // - rest geometry slots
            // - contact models
            // - subscene models
            // - geometry atlas
            data["geometry_next_id"]      = snapshot.m_geometry_next_id;
            data["rest_geometry_next_id"] = snapshot.m_rest_geometry_next_id;
            if(!snapshot.m_diff_parameters.empty())
                data["diff_parameters"] = snapshot.m_diff_parameters;
            build_geometry_atlas_from_scene_snapshot(snapshot, data, ga);
        }
        return j;
    }

    SceneSnapshot from_json(const Json& j)
    {
        SceneSnapshot snapshot;
        auto          meta_it = j.find(builtin::__meta__);
        if(meta_it == j.end())
        {
            UIPC_WARN_WITH_LOCATION("Can not find __meta__ in json");
            return snapshot;
        }
        auto& meta = *meta_it;
        if(meta["type"] != UIPC_TO_STRING(SceneSnapshot))
        {
            UIPC_WARN_WITH_LOCATION("Invalid type in __meta__, expected `SceneSnapshot`");
            return snapshot;
        }
        auto data_it = j.find(builtin::__data__);
        if(data_it == j.end())
        {
            UIPC_WARN_WITH_LOCATION("Can not find __data__ in json");
            return snapshot;
        }
        auto& data = *data_it;
        if(auto it = data.find("diff_parameters"); it != data.end())
            it->get_to(snapshot.m_diff_parameters);

        // 1) Build geometry atlas
        GeometryAtlas ga;
        {
            auto& geometry_atlas_json = data["geometry_atlas"];
            ga.from_json(geometry_atlas_json);
        }

        // 2) Retrieve config
        {
            auto config = ga.find("config");
            if(config)
            {
                snapshot.m_config =
                    uipc::make_shared<geometry::AttributeCollection>(*config);
            }
            else
            {
                UIPC_WARN_WITH_LOCATION("Config not found in geometry atlas");
            }
        }

        // 3) Retrieve contact tabular
        {
            auto& contact_tabular = data["contact_tabular"];
            snapshot.m_contact_default_model_user_set =
                contact_tabular.value("default_model_user_set", false);
            vector<ContactElement> ce;
            auto element_it = contact_tabular.find("contact_elements");
            if(element_it != contact_tabular.end())
            {
                auto& elements = *element_it;
                if(elements.is_array())
                {
                    ce = elements.get<vector<ContactElement>>();
                }
                else
                {
                    UIPC_WARN_WITH_LOCATION("contact_elements is not an array");
                }
            }
            else
            {
                UIPC_WARN_WITH_LOCATION("Can not find `contact_elements` in contact_tabular");
            }

            // contact models
            auto contact_models = ga.find("contact_models");
            if(contact_models && !ce.empty())
            {
                snapshot.m_contact_models =
                    uipc::make_shared<geometry::AttributeCollection>(*contact_models);
                snapshot.m_contact_elements = ce;
            }
        }

        // 4) Retrieve subscene tabular
        {
            auto&                   subscene_tabular = data["subscene_tabular"];
            vector<SubsceneElement> se;
            auto element_it = subscene_tabular.find("subscene_elements");
            if(element_it != subscene_tabular.end())
            {
                auto& elements = *element_it;
                if(elements.is_array())
                {
                    se = elements.get<vector<SubsceneElement>>();
                }
                else
                {
                    UIPC_WARN_WITH_LOCATION("subscene_elements is not an array");
                }
            }
            else
            {
                UIPC_WARN_WITH_LOCATION("Can not find `subscene_elements` in subscene_tabular");
            }

            // subscene models
            auto subscene_models = ga.find("subscene_models");
            if(subscene_models && !se.empty())
            {
                snapshot.m_subscene_models =
                    uipc::make_shared<geometry::AttributeCollection>(*subscene_models);
                snapshot.m_subscene_elements = se;
            }
        }

        // 5) Retrieve objects
        {
            auto& objects_json = data["object_collection"];
            uipc::core::from_json(objects_json, snapshot.m_object_collection);
        }

        // 6) Recover geometry slots & rest geometry slots
        {
            snapshot.m_geometry_next_id = data.value("geometry_next_id", IndexT{-1});
            snapshot.m_rest_geometry_next_id =
                data.value("rest_geometry_next_id", IndexT{-1});

            auto& geometry_slots_json      = data["geometry_slots"];
            auto& rest_geometry_slots_json = data["rest_geometry_slots"];

            auto build_from_geo_slots =
                [&ga](const Json&                                   slots_json,
                      unordered_map<IndexT, S<geometry::Geometry>>& geos)
            {
                for(auto& slot_json : slots_json)
                {
                    auto id    = slot_json["id"].get<IndexT>();
                    auto index = slot_json["index"].get<IndexT>();
                    UIPC_ASSERT_THROW(id >= 0, "Geometry slot id {} must be non-negative.", id);
                    auto geometry_slot = ga.find(index);
                    UIPC_ASSERT_THROW(geometry_slot,
                                      "Geometry slot with id {} not found in geometry atlas",
                                      index);
                    auto this_geo_slot = geometry_slot->clone();
                    this_geo_slot->id(id);
                    auto [_, inserted] =
                        geos.emplace(id,
                                     std::static_pointer_cast<geometry::Geometry>(
                                         this_geo_slot->geometry().clone()));
                    UIPC_ASSERT_THROW(inserted, "Duplicate geometry slot id {}.", id);
                }
            };

            auto& geometry_collection      = snapshot.m_geometries;
            auto& rest_geometry_collection = snapshot.m_rest_geometries;

            build_from_geo_slots(geometry_slots_json, geometry_collection);
            build_from_geo_slots(rest_geometry_slots_json, rest_geometry_collection);

            UIPC_ASSERT_THROW(geometry_collection.size()
                                  == rest_geometry_collection.size(),
                              "Geometry and rest geometry counts do not match ({} != {}).",
                              geometry_collection.size(),
                              rest_geometry_collection.size());
            for(auto&& [id, _] : geometry_collection)
            {
                UIPC_ASSERT_THROW(rest_geometry_collection.contains(id),
                                  "Rest geometry with id {} is missing.",
                                  id);
            }

            auto validate_next_id = [](const auto& geos, IndexT next_id, std::string_view label)
            {
                IndexT inferred_next_id = 0;
                for(auto&& [id, _] : geos)
                    inferred_next_id = std::max(inferred_next_id, id + 1);

                UIPC_ASSERT_THROW(next_id < 0 || next_id >= inferred_next_id,
                                  "{} next id {} is smaller than the inferred next id {}.",
                                  label,
                                  next_id,
                                  inferred_next_id);
            };
            validate_next_id(geometry_collection, snapshot.m_geometry_next_id, "Geometry");
            validate_next_id(rest_geometry_collection, snapshot.m_rest_geometry_next_id, "Rest geometry");
            UIPC_ASSERT_THROW(snapshot.m_geometry_next_id == snapshot.m_rest_geometry_next_id,
                              "Geometry and rest geometry next ids do not match ({} != {}).",
                              snapshot.m_geometry_next_id,
                              snapshot.m_rest_geometry_next_id);
        }

        return snapshot;
    }

    Scene from_snapshot(const SceneSnapshot& snapshot)
    {
        geometry::GeometryFactory gf;

        // 1) Config
        Scene scene;
        scene.config().build_from(*snapshot.m_config);
        // Use the internal accessor to preserve diff_sim/enable as serialized.
        auto& parameters = scene.m_internal->diff_sim().parameters();
        parameters.resize(snapshot.m_diff_parameters.size());
        std::ranges::copy(snapshot.m_diff_parameters, diff_sim::view(parameters).begin());

        // 2) Contact tabular
        scene.contact_tabular().build_from(*snapshot.m_contact_models,
                                           snapshot.m_contact_elements,
                                           snapshot.m_contact_default_model_user_set);
        // 3) Subscene tabular
        scene.subscene_tabular().build_from(*snapshot.m_subscene_models,
                                            snapshot.m_subscene_elements);

        // 4) Geometry and rest geometry
        {
            auto build_geometries =
                [&gf](const unordered_map<IndexT, S<geometry::Geometry>>& geometries,
                      geometry::GeometryCollection& geometry_collection,
                      IndexT                        next_id)
            {
                vector<S<geometry::GeometrySlot>> geometry_slots;
                geometry_slots.reserve(geometries.size());
                for(auto&& [id, geo] : geometries)
                {
                    geometry_slots.push_back(gf.create_slot(id, *geo));
                }
                geometry_collection.build_from(geometry_slots, next_id);
            };

            build_geometries(snapshot.m_geometries,
                             scene.m_internal->geometries(),
                             snapshot.m_geometry_next_id);

            build_geometries(snapshot.m_rest_geometries,
                             scene.m_internal->rest_geometries(),
                             snapshot.m_rest_geometry_next_id);
        }

        // 5) Objects
        auto&             objects = snapshot.m_object_collection.m_objects;
        vector<S<Object>> object_slots;
        object_slots.reserve(objects.size());
        for(auto&& [id, obj] : objects)
        {
            auto object =
                uipc::make_shared<Object>(*scene.m_internal, obj.m_id, obj.m_name);
            object->build_from(obj.m_geometries);
            object_slots.push_back(std::move(object));
        }
        scene.m_internal->objects().build_from(object_slots,
                                               snapshot.m_object_collection.m_next_id);

        return scene;
    }

    Json commit_to_json(const SceneSnapshotCommit& commit)
    {
        UIPC_ASSERT_THROW(commit.m_is_valid, "Can not serialize an invalid SceneSnapshotCommit.");

        Json                j = Json::object();
        GeometryAtlasCommit gac;

        auto& meta = j[builtin::__meta__];
        {
            meta["type"] = UIPC_TO_STRING(SceneSnapshotCommit);
        }
        auto& data = j[builtin::__data__];
        {
            // config
            gac.create("config", *commit.m_config);
            if(commit.m_diff_parameters)
                data["diff_parameters"] = *commit.m_diff_parameters;

            // contact_tabular
            auto& contact_tabular               = data["contact_tabular"];
            contact_tabular["contact_elements"] = commit.m_contact_elements;
            contact_tabular["default_model_user_set"] = commit.m_contact_default_model_user_set;
            gac.create("contact_models", *commit.m_contact_models);

            // subscene_tabular
            auto& subscene_tabular                = data["subscene_tabular"];
            subscene_tabular["subscene_elements"] = commit.m_subscene_elements;
            gac.create("subscene_models", *commit.m_subscene_models);

            // constitution_tabular
            // don't need to store constitution tabular
            // this will be recovered from geometries

            // objects
            auto& objects_json = data["object_collection"];
            uipc::core::to_json(objects_json, commit.m_object_collection);

            // geometry slots
            auto& geo_slots_json = data["geometry_slots"] = Json::array();
            auto& rest_geo_slots_json = data["rest_geometry_slots"] = Json::array();

            data["removed_geometry_ids"] = commit.m_removed_geometry_ids;
            data["removed_rest_geometry_ids"] = commit.m_removed_rest_geometry_ids;
            data["geometry_next_id"]      = commit.m_geometry_next_id;
            data["rest_geometry_next_id"] = commit.m_rest_geometry_next_id;

            auto setup = [&](Json& slots_json,
                             const unordered_map<IndexT, S<geometry::GeometryCommit>>& geos)
            {
                for(auto& [id, geo] : geos)
                {
                    Json slot_json     = Json::object();
                    slot_json["id"]    = id;
                    slot_json["index"] = gac.create(*geo);
                    slots_json.push_back(slot_json);
                }
            };

            setup(geo_slots_json, commit.m_geometries);
            setup(rest_geo_slots_json, commit.m_rest_geometries);

            // geometry atlas
            data["geometry_atlas"] = gac.to_json();
        }
        return j;
    }

    SceneSnapshotCommit commit_from_json(const Json& json)
    {
        SceneSnapshotCommit commit;
        GeometryAtlasCommit gac;
        try
        {
            do
            {
                auto meta_it = json.find(builtin::__meta__);
                if(meta_it == json.end())
                {
                    UIPC_WARN_WITH_LOCATION("Can not find __meta__ in json");
                    commit.m_is_valid = false;
                    break;
                }

                auto& meta = *meta_it;
                if(meta["type"] != UIPC_TO_STRING(SceneSnapshotCommit))
                {
                    UIPC_WARN_WITH_LOCATION("Invalid type in __meta__, expected `SceneSnapshotCommit`");
                    commit.m_is_valid = false;
                    break;
                }

                auto data_it = json.find(builtin::__data__);
                if(data_it == json.end())
                {
                    UIPC_WARN_WITH_LOCATION("Can not find __data__ in json");
                    commit.m_is_valid = false;
                    break;
                }

                auto& data = *data_it;
                if(auto it = data.find("diff_parameters"); it != data.end())
                    it->get_to(commit.m_diff_parameters.emplace());

                // 1) Build geometry atlas commit
                {
                    auto geometry_atlas_it = data.find("geometry_atlas");
                    if(geometry_atlas_it == data.end())
                    {
                        UIPC_WARN_WITH_LOCATION("Can not find `geometry_atlas` in json");
                        commit.m_is_valid = false;
                        break;
                    }

                    auto& geometry_atlas_json = *geometry_atlas_it;
                    gac.from_json(geometry_atlas_json);
                }

                // 2) Retrieve config
                {
                    auto config = gac.find("config");
                    if(!config)
                    {
                        UIPC_WARN_WITH_LOCATION("Config not found in geometry atlas");
                        commit.m_is_valid = false;
                        break;
                    }
                    commit.m_config =
                        uipc::make_shared<geometry::AttributeCollectionCommit>(*config);
                }

                // 3) Build object collection commit
                {
                    auto object_collection_it = data.find("object_collection");
                    if(object_collection_it == data.end())
                    {
                        UIPC_WARN_WITH_LOCATION("Can not find `object_collection` in json");
                        commit.m_is_valid = false;
                        break;
                    }
                    auto& objects_json = *object_collection_it;
                    uipc::core::from_json(objects_json, commit.m_object_collection);
                }


                // 4) Retrieve contact tabular
                {
                    auto contact_tabular_it = data.find("contact_tabular");
                    if(contact_tabular_it == data.end())
                    {
                        UIPC_WARN_WITH_LOCATION("Can not find `contact_tabular` in json");
                        commit.m_is_valid = false;
                        break;
                    }

                    auto& contact_tabular = *contact_tabular_it;
                    auto contact_element_it = contact_tabular.find("contact_elements");
                    if(contact_element_it == contact_tabular.end())
                    {
                        UIPC_WARN_WITH_LOCATION("Can not find `contact_elements` in contact_tabular");
                        commit.m_is_valid = false;
                        break;
                    }

                    auto& contact_element = *contact_element_it;
                    commit.m_contact_elements =
                        contact_element.get<vector<ContactElement>>();
                    commit.m_contact_default_model_user_set =
                        contact_tabular.value("default_model_user_set", false);
                    auto contact_models = gac.find("contact_models");
                    if(!contact_models)
                    {
                        UIPC_WARN_WITH_LOCATION("Contact models not found in geometry atlas");
                        commit.m_is_valid = false;
                        break;
                    }
                    commit.m_contact_models =
                        uipc::make_shared<geometry::AttributeCollectionCommit>(*contact_models);
                }

                // 5) Retrieve subscene tabular
                {
                    auto subscene_tabular_it = data.find("subscene_tabular");
                    if(subscene_tabular_it == data.end())
                    {
                        UIPC_WARN_WITH_LOCATION("Can not find `subscene_tabular` in json");
                        commit.m_is_valid = false;
                        break;
                    }

                    auto& subscene_tabular = *subscene_tabular_it;
                    auto subscene_element_it = subscene_tabular.find("subscene_elements");
                    if(subscene_element_it == subscene_tabular.end())
                    {
                        UIPC_WARN_WITH_LOCATION("Can not find `subscene_elements` in subscene_tabular");
                        commit.m_is_valid = false;
                        break;
                    }

                    auto& subscene_element = *subscene_element_it;
                    commit.m_subscene_elements =
                        subscene_element.get<vector<SubsceneElement>>();
                    auto subscene_models = gac.find("subscene_models");
                    if(!subscene_models)
                    {
                        UIPC_WARN_WITH_LOCATION("Subscene models not found in geometry atlas");
                        commit.m_is_valid = false;
                        break;
                    }
                    commit.m_subscene_models =
                        uipc::make_shared<geometry::AttributeCollectionCommit>(*subscene_models);
                }

                // 6) Recover geometry slots & rest geometry slots
                auto geometry_slots_it      = data.find("geometry_slots");
                auto rest_geometry_slots_it = data.find("rest_geometry_slots");
                if(geometry_slots_it == data.end() || rest_geometry_slots_it == data.end()
                   || !geometry_slots_it->is_array() || !rest_geometry_slots_it->is_array())
                {
                    UIPC_WARN_WITH_LOCATION("Geometry slots and rest geometry slots must be arrays.");
                    commit.m_is_valid = false;
                    break;
                }

                commit.m_removed_geometry_ids =
                    data.value("removed_geometry_ids", vector<IndexT>{});
                commit.m_removed_rest_geometry_ids =
                    data.value("removed_rest_geometry_ids", vector<IndexT>{});
                commit.m_geometry_next_id = data.value("geometry_next_id", IndexT{-1});
                commit.m_rest_geometry_next_id =
                    data.value("rest_geometry_next_id", IndexT{-1});

                auto normalize_ids = [](vector<IndexT>& ids)
                {
                    std::ranges::sort(ids);
                    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
                };
                normalize_ids(commit.m_removed_geometry_ids);
                normalize_ids(commit.m_removed_rest_geometry_ids);

                auto build_geo_commits =
                    [&gac](const Json& commits_json,
                           unordered_map<IndexT, S<geometry::GeometryCommit>>& geo_commits)
                {
                    for(auto& slot_json : commits_json)
                    {
                        IndexT id    = slot_json["id"].get<IndexT>();
                        IndexT index = slot_json["index"].get<IndexT>();
                        auto   geometry_commit = gac.find(index);
                        if(geometry_commit == nullptr || !geometry_commit->is_valid())
                        {
                            UIPC_WARN_WITH_LOCATION("Geometry commit with atlas id {} is missing or invalid.",
                                                    index);
                            return false;
                        }

                        auto [_, inserted] = geo_commits.emplace(
                            id, uipc::make_shared<geometry::GeometryCommit>(*geometry_commit));
                        if(!inserted)
                        {
                            UIPC_WARN_WITH_LOCATION("Duplicate geometry commit id {}.", id);
                            return false;
                        }
                    }
                    return true;
                };

                if(!build_geo_commits(*geometry_slots_it, commit.m_geometries)
                   || !build_geo_commits(*rest_geometry_slots_it, commit.m_rest_geometries))
                {
                    commit.m_is_valid = false;
                    break;
                }

                if(commit.m_geometries.size() != commit.m_rest_geometries.size()
                   || commit.m_removed_geometry_ids != commit.m_removed_rest_geometry_ids
                   || commit.m_geometry_next_id != commit.m_rest_geometry_next_id)
                {
                    UIPC_WARN_WITH_LOCATION(
                        "Geometry and rest geometry commits do not describe the "
                        "same topology.");
                    commit.m_is_valid = false;
                    break;
                }

                for(auto&& [id, _] : commit.m_geometries)
                {
                    if(!commit.m_rest_geometries.contains(id)
                       || std::ranges::binary_search(commit.m_removed_geometry_ids, id))
                    {
                        UIPC_WARN_WITH_LOCATION(
                            "Geometry commit id {} is missing from the rest geometry "
                            "commit or is also marked as removed.",
                            id);
                        commit.m_is_valid = false;
                        break;
                    }
                }
            } while(0);
        }
        catch(const std::exception& e)
        {
            UIPC_WARN_WITH_LOCATION("Failed to parse SceneSnapshotCommit from json: {}",
                                    e.what());
            commit.m_is_valid = false;
        }

        if(!commit.m_is_valid)
        {
            UIPC_WARN_WITH_LOCATION("Invalid SceneSnapshotCommit json");
        }

        return commit;
    }
};

SceneFactory::SceneFactory()
    : m_impl(uipc::make_unique<Impl>())
{
}

SceneFactory::~SceneFactory() = default;

Scene SceneFactory::from_snapshot(const SceneSnapshot& snapshot)
{
    return m_impl->from_snapshot(snapshot);
}

SceneSnapshot SceneFactory::from_json(const Json& j)
{
    return m_impl->from_json(j);
}

Json SceneFactory::to_json(const SceneSnapshot& scene)
{
    return m_impl->to_json(scene);
}

SceneSnapshotCommit SceneFactory::commit_from_json(const Json& json)
{
    return m_impl->commit_from_json(json);
}

Json SceneFactory::commit_to_json(const SceneSnapshotCommit& scene)
{
    return m_impl->commit_to_json(scene);
}
}  // namespace uipc::core
