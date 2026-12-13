#include <uipc/core/contact_model.h>
#include <uipc/core/contact_tabular.h>
#include <uipc/common/log.h>
#include <algorithm>
#include <uipc/common/map.h>
#include <uipc/common/unit.h>
#include <uipc/geometry/attribute_collection.h>
#include <uipc/builtin/attribute_name.h>
#include "scene_default_config.h"
#include <cmath>

namespace std
{
template <>
struct less<uipc::Vector2i>
{
    bool operator()(const uipc::Vector2i& L, const uipc::Vector2i& R) const
    {
        return L.x() < R.x() || (L.x() == R.x() && L.y() < R.y());
    }
};
}  // namespace std

namespace uipc::core
{
static void validate_contact_coefficients(Float friction_rate, Float resistance)
{
    UIPC_ASSERT_THROW(std::isfinite(friction_rate) && friction_rate >= 0,
                      "Contact friction rate must be finite and non-negative, got {}.",
                      friction_rate);
    // Negative finite resistance selects adaptive stiffness.
    UIPC_ASSERT_THROW(std::isfinite(resistance),
                      "Contact resistance must be finite, got {}.",
                      resistance);
}

void validate_contact_models(const geometry::AttributeCollection& models)
{
    const auto friction   = models.find<Float>("friction_rate");
    const auto resistance = models.find<Float>("resistance");
    UIPC_ASSERT_THROW(friction && resistance, "Missing contact model coefficients.");
    const auto rates       = friction->view();
    const auto stiffnesses = resistance->view();
    for(SizeT i = 0; i < models.size(); ++i)
        validate_contact_coefficients(rates[i], stiffnesses[i]);
}

class ContactTabular::Impl
{
  public:
    Impl() noexcept
    {
        m_elements.reserve(64);

        // create the contact models.
        m_topo           = m_models.create<Vector2i>("topo");
        m_friction_rates = m_models.create<Float>("friction_rate");
        m_resistances    = m_models.create<Float>("resistance");
        m_is_enabled     = m_models.create<IndexT>("is_enabled");

        // reserve the memory for contact models.
        m_models.reserve(m_model_capacity);

        auto default_element = create("default");
        insert(default_element, default_element, 0.5, 1.0_GPa, true, default_config());
        m_default_model_user_set = false;
    }

    ContactElement create(std::string_view name) noexcept
    {
        auto   id = current_element_id();
        string name_str{name};
        if(name_str.empty())
            name_str = fmt::format("#{}", id);

        m_elements.push_back(ContactElement(id, name_str));

        return m_elements.back();
    }

    IndexT insert(const ContactElement& L,
                  const ContactElement& R,
                  Float                 friction_rate,
                  Float                 resistance,
                  bool                  enable,
                  const Json&           config)
    {
        validate_config(config, "ContactTabular::insert");
        validate_contact_coefficients(friction_rate, resistance);
        Vector2i ids = {L.id(), R.id()};

        // check if the contact element id is valid.
        UIPC_ASSERT_THROW(L.id() < current_element_id() && L.id() >= 0
                              && R.id() < current_element_id() && R.id() >= 0,
                          "Invalid contact element id, id should be in [{},{}), your L={}, R={}.",
                          0,
                          current_element_id(),
                          L.id(),
                          R.id());

        // check if the name is matched.
        UIPC_ASSERT_THROW(m_elements[L.id()].name() == L.name()
                              && m_elements[R.id()].name() == R.name(),
                          "Contact element name is not matched, L=<{},{}({} required)>, R=<{},{}({} required)>,"
                          "It seems the contact element and contact model don't come from the same ContactTabular.",
                          L.id(),
                          L.name(),
                          m_elements[L.id()].name(),
                          R.id(),
                          R.name(),
                          m_elements[R.id()].name());

        // ensure ids.x() < ids.y(), because the contact model is symmetric.
        if(ids.x() > ids.y())
            std::swap(ids.x(), ids.y());

        auto it = m_model_map.find(ids);

        IndexT index;

        if(it != m_model_map.end())
        {
            // replace the existing contact model
            index = it->second;
        }
        else
        {
            index            = m_models.size();
            m_model_map[ids] = index;

            _append_contact_models();
        }

        view(*m_topo)[index]           = ids;
        view(*m_friction_rates)[index] = friction_rate;
        view(*m_resistances)[index]    = resistance;
        view(*m_is_enabled)[index]     = enable;
        if(index == 0)
            m_default_model_user_set = true;

        return index;
    }

    IndexT current_element_id() const noexcept
    {
        return static_cast<IndexT>(m_elements.size());
    }

    IndexT index_at(IndexT i, IndexT j) const
    {
        Vector2i ids{i, j};
        if(ids.x() > ids.y())
            std::swap(ids.x(), ids.y());

        auto it = m_model_map.find(ids);
        return it != m_model_map.end() ? it->second : -1;
    }

    ContactModel at(IndexT i, IndexT j) const
    {
        auto idx = index_at(i, j);

        // UIPC-SPEC:
        // If the contact model between two contact elements is not defined,
        // the default contact model will be used.
        if(idx < 0)
            idx = 0;

        auto friction_rate = m_friction_rates->view()[idx];
        auto resistance    = m_resistances->view()[idx];
        bool enable        = m_is_enabled->view()[idx];

        return ContactModel{Vector2i{i, j}, friction_rate, resistance, enable, Json::object()};
    }

    void default_model(Float friction_rate, Float resistance, bool enable, const Json& config)
    {
        validate_config(config, "ContactTabular::default_model");
        validate_contact_coefficients(friction_rate, resistance);
        view(*m_friction_rates)[0] = friction_rate;
        view(*m_resistances)[0]    = resistance;
        view(*m_is_enabled)[0]     = enable;
        m_default_model_user_set   = true;
    }

    ContactModel default_model() const noexcept { return at(0, 0); }

    ContactElement default_element() noexcept { return m_elements.front(); }


    const geometry::AttributeCollection& contact_models() const noexcept
    {
        return m_models;
    }

    geometry::AttributeCollection& contact_models() noexcept
    {
        return m_models;
    }


    SizeT element_count() const noexcept { return m_elements.size(); }


    static Json default_config() noexcept { return Json::object(); }

    static void validate_config(const Json& config, std::string_view caller)
    {
        UIPC_ASSERT_THROW(config.is_object() && config.empty(),
                          "{} does not define per-model config keys; expected an empty "
                          "object, got {}. Use friction_rate, resistance, and enable for "
                          "supported contact behavior.",
                          caller,
                          config.dump());
    }

    vector<ContactElement>        m_elements;
    geometry::AttributeCollection m_models;
    SizeT                         m_model_capacity = 1024;

    mutable map<Vector2i, IndexT> m_model_map;

    mutable S<geometry::AttributeSlot<Vector2i>> m_topo;
    mutable S<geometry::AttributeSlot<Float>>    m_friction_rates;
    mutable S<geometry::AttributeSlot<Float>>    m_resistances;

    bool                                       m_default_model_user_set = false;
    mutable S<geometry::AttributeSlot<IndexT>> m_is_enabled;

    void _append_contact_models()
    {
        auto new_size = m_models.size() + 1;
        if(m_model_capacity < new_size)
        {
            m_model_capacity *= 2;
            m_models.reserve(m_model_capacity);
        }
        m_models.resize(new_size);
    }

    void build_from(const geometry::AttributeCollection& ac,
                    span<const ContactElement>           ce,
                    bool                                 default_model_user_set)
    {
        m_elements.clear();
        m_elements = vector<ContactElement>(ce.begin(), ce.end());

        m_models                 = ac;
        m_default_model_user_set = default_model_user_set;
        m_topo                   = m_models.find<Vector2i>("topo");
        UIPC_ASSERT_THROW(m_topo, "Contact model topology is not found, please check the attribute collection.");
        m_friction_rates = m_models.find<Float>("friction_rate");
        UIPC_ASSERT_THROW(m_friction_rates, "Contact model friction rates is not found, please check the attribute collection.");
        m_resistances = m_models.find<Float>("resistance");
        UIPC_ASSERT_THROW(m_resistances, "Contact model resistances is not found, please check the attribute collection.");
        m_is_enabled = m_models.find<IndexT>("is_enabled");
        UIPC_ASSERT_THROW(m_is_enabled, "Contact model is_enabled is not found, please check the attribute collection.");

        m_model_map.clear();
        auto topo_view = m_topo->view();
        for(SizeT i = 0; i < topo_view.size(); ++i)
        {
            auto ids         = topo_view[i];
            m_model_map[ids] = i;
        }
    }

    void update_from(const geometry::AttributeCollectionCommit& ac,
                     span<const ContactElement>                 ce,
                     bool default_model_user_set)
    {
        m_elements.clear();
        m_elements = vector<ContactElement>(ce.begin(), ce.end());

        m_models.update_from(ac);
        m_default_model_user_set = default_model_user_set;
        m_topo                   = m_models.find<Vector2i>("topo");
        UIPC_ASSERT_THROW(m_topo, "Contact model topology is not found, please check the attribute collection.");
        m_friction_rates = m_models.find<Float>("friction_rate");
        UIPC_ASSERT_THROW(m_friction_rates, "Contact model friction rates is not found, please check the attribute collection.");
        m_resistances = m_models.find<Float>("resistance");
        UIPC_ASSERT_THROW(m_resistances, "Contact model resistances is not found, please check the attribute collection.");
        m_is_enabled = m_models.find<IndexT>("is_enabled");
        UIPC_ASSERT_THROW(m_is_enabled, "Contact model is_enabled is not found, please check the attribute collection.");

        m_model_map.clear();
        auto topo_view = m_topo->view();
        for(SizeT i = 0; i < topo_view.size(); ++i)
        {
            auto ids         = topo_view[i];
            m_model_map[ids] = i;
        }
    }
};

ContactTabular::ContactTabular() noexcept
    : m_impl(uipc::make_unique<Impl>())
{
}

ContactTabular::~ContactTabular() noexcept {}

ContactElement ContactTabular::create(std::string_view name) noexcept
{
    return m_impl->create(name);
}

IndexT ContactTabular::insert(const ContactElement& L,
                              const ContactElement& R,
                              Float                 friction_rate,
                              Float                 resistance,
                              bool                  enable,
                              const Json&           config)
{
    return m_impl->insert(L, R, friction_rate, resistance, enable, config);
}

ContactModel ContactTabular::at(IndexT i, IndexT j) const
{
    return m_impl->at(i, j);
}

void ContactTabular::default_model(Float friction_rate, Float resistance, bool enable, const Json& config)
{
    m_impl->default_model(friction_rate, resistance, enable, config);
}

ContactElement ContactTabular::default_element() noexcept
{
    return m_impl->default_element();
}

ContactModel ContactTabular::default_model() const noexcept
{
    return m_impl->default_model();
}

bool ContactTabular::default_model_is_user_set() const noexcept
{
    return m_impl->m_default_model_user_set;
}

ContactModelCollection ContactTabular::contact_models() noexcept
{
    return m_impl->contact_models();
}

CContactModelCollection ContactTabular::contact_models() const noexcept
{
    return m_impl->contact_models();
}

geometry::AttributeCollection& ContactTabular::internal_contact_models() const noexcept
{
    return m_impl->contact_models();
}

span<ContactElement> ContactTabular::contact_elements() const noexcept
{
    return m_impl->m_elements;
}

SizeT ContactTabular::element_count() const noexcept
{
    return m_impl->element_count();
}

Json ContactTabular::default_config() noexcept
{
    return Impl::default_config();
}

void ContactTabular::build_from(const geometry::AttributeCollection& ac,
                                span<const ContactElement>           ce,
                                bool default_model_user_set)
{
    m_impl->build_from(ac, ce, default_model_user_set);
}

void ContactTabular::update_from(const geometry::AttributeCollectionCommit& ac,
                                 span<const ContactElement>                 ce,
                                 bool default_model_user_set)
{
    m_impl->update_from(ac, ce, default_model_user_set);
}

void to_json(Json& j, const ContactTabular& ct)
{
    j["contact_elements"]       = ct.contact_elements();
    j["contact_models"]         = ct.contact_models().to_json();
    j["default_model_user_set"] = ct.default_model_is_user_set();
}
}  // namespace uipc::core
