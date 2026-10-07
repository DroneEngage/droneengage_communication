#include <iostream>

#include "de_outbound_queue.hpp"

using namespace de::andruav_servers;

DeOutClass de::andruav_servers::deClassify (const int mt, const bool is_system,
                                           const DeOutboundConfig& cfg)
{
    if (is_system) return DeOutClass::CRITICAL;
    if (cfg.critical_message_types.count(mt)) return DeOutClass::CRITICAL;
    if (cfg.latest_wins_message_types.count(mt)) return DeOutClass::LATEST_WINS;
    return DeOutClass::MUST_DELIVER;
}


static bool parseSize (const Json_de& o, const char* key, size_t& out)
{
    if (!o.contains(key)) return true;
    if (!o[key].is_number() || o[key].get<int64_t>() <= 0)
    {
        std::cerr << "outbound_queue." << key << ": not a positive number - "
                  << "using default" << std::endl;
        return false;
    }
    out = (size_t) o[key].get<int64_t>();
    return true;
}

static bool parseInt64 (const Json_de& o, const char* key, int64_t& out)
{
    if (!o.contains(key)) return true;
    if (!o[key].is_number() || o[key].get<int64_t>() <= 0)
    {
        std::cerr << "outbound_queue." << key << ": not a positive number - "
                  << "using default" << std::endl;
        return false;
    }
    out = o[key].get<int64_t>();
    return true;
}

static bool parseMtSet (const Json_de& o, const char* key, std::set<int>& out)
{
    if (!o.contains(key)) return true;
    if (!o[key].is_array())
    {
        std::cerr << "outbound_queue." << key << ": not an array - "
                  << "using default" << std::endl;
        return false;
    }
    std::set<int> s;
    for (const Json_de& v : o[key])
    {
        if (!v.is_number_integer())
        {
            std::cerr << "outbound_queue." << key << ": non-integer entry - "
                      << "using default" << std::endl;
            return false;
        }
        s.insert(v.get<int>());
    }
    out = std::move(s);
    return true;
}

template <typename T>
static bool parseLevelArray (const Json_de& o, const char* key, T arr[4])
{
    if (!o.contains(key)) return true;
    const Json_de& v = o[key];
    if (!v.is_array() || v.size() != 4)
    {
        std::cerr << "outbound_queue." << key << ": not a 4-element array - "
                  << "using default" << std::endl;
        return false;
    }
    T tmp[4];
    for (size_t i = 0; i < 4; ++i)
    {
        if (!v[i].is_number())
        {
            std::cerr << "outbound_queue." << key << ": non-numeric entry - "
                      << "using default" << std::endl;
            return false;
        }
        tmp[i] = v[i].get<T>();
        if (i > 0 && tmp[i] < tmp[i - 1])
        {
            std::cerr << "outbound_queue." << key << ": not non-decreasing - "
                      << "using default" << std::endl;
            return false;
        }
    }
    for (size_t i = 0; i < 4; ++i) arr[i] = tmp[i];
    return true;
}

DeOutboundConfig de::andruav_servers::deParseOutboundConfig (const Json_de& cfg_root)
{
    DeOutboundConfig cfg;
    if (!cfg_root.is_object() || !cfg_root.contains("outbound_queue") ||
        !cfg_root["outbound_queue"].is_object())
        return cfg;

    const Json_de& o = cfg_root["outbound_queue"];
    if (o.contains("enabled"))
    {
        if (o["enabled"].is_boolean()) cfg.enabled = o["enabled"].get<bool>();
        else std::cerr << "outbound_queue.enabled: not a boolean - "
                       << "using default" << std::endl;
    }
    parseSize(o, "max_bytes", cfg.max_bytes);
    parseSize(o, "max_messages", cfg.max_messages);
    parseSize(o, "critical_max_messages", cfg.critical_max_messages);
    parseMtSet(o, "critical_message_types", cfg.critical_message_types);
    parseMtSet(o, "latest_wins_message_types", cfg.latest_wins_message_types);
    parseMtSet(o, "coalesce_message_types", cfg.coalesce_message_types);
    parseInt64(o, "window_ms", cfg.window_ms);
    parseLevelArray(o, "level_fill_pct", cfg.level_fill_pct);
    parseLevelArray(o, "level_sojourn_ms", cfg.level_sojourn_ms);
    parseLevelArray(o, "down_after_ms", cfg.down_after_ms);
    return cfg;
}


// -------------------------------------------------------------- queue

CDeOutboundQueue::CDeOutboundQueue (const DeOutboundConfig& cfg)
    : m_cfg(cfg)
{
}

DeOutPushResult CDeOutboundQueue::push (DeOutEntry e)
{
    std::lock_guard<std::mutex> lock(m_mutex);

    if (!m_cfg.enabled)
    {
        // unbounded FIFO - every class appends in arrival order
        m_shared_bytes += e.data.size();
        m_shared.push_back(std::move(e));
        return DeOutPushResult::ACCEPTED;
    }

    std::deque<DeOutEntry>& lane =
        e.cls == DeOutClass::CRITICAL ? m_critical : m_shared;

    if (!e.key.empty())
    {
        for (DeOutEntry& q : lane)
        {
            if (q.key.empty() || q.key != e.key) continue;
            if (e.mode == DeOutKeyMode::KEEP_FIRST)
            {
                ++m_deduped;
                return DeOutPushResult::DEDUPED;
            }
            if (e.mode == DeOutKeyMode::REPLACE)
            {
                // same slot, newest payload (roster; a coalesced
                // telemetry type keeps its queue position)
                if (&lane == &m_shared)
                    m_shared_bytes = m_shared_bytes - q.data.size() + e.data.size();
                q.data = std::move(e.data);
                q.finalize = std::move(e.finalize);
                ++m_coalesced;
                return DeOutPushResult::COALESCED;
            }
            break;  // a key without a mode never dedupes
        }
    }

    if (e.cls == DeOutClass::CRITICAL)
    {
        if (m_critical.size() >= m_cfg.critical_max_messages)
        {
            m_critical.pop_front();
            ++m_dropped[(int) DeOutClass::CRITICAL];
        }
        m_critical.push_back(std::move(e));
        return DeOutPushResult::ACCEPTED;
    }

    const size_t need = e.data.size();
    while (!m_shared.empty() &&
           (m_shared_bytes + need > m_cfg.max_bytes ||
            m_shared.size() + 1 > m_cfg.max_messages))
    {
        // the oldest latest_wins goes first, then the oldest must_deliver
        auto it = m_shared.begin();
        for (auto i = m_shared.begin(); i != m_shared.end(); ++i)
            if (i->cls == DeOutClass::LATEST_WINS) { it = i; break; }
        ++m_dropped[(int) it->cls];
        m_shared_bytes -= it->data.size();
        m_shared.erase(it);
    }
    m_shared_bytes += need;
    m_shared.push_back(std::move(e));
    return DeOutPushResult::ACCEPTED;
}

bool CDeOutboundQueue::pop (DeOutEntry& out, const int64_t now_ms,
                            int64_t& sojourn_ms)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    std::deque<DeOutEntry>& lane = m_critical.empty() ? m_shared : m_critical;
    if (lane.empty()) return false;
    sojourn_ms = now_ms - lane.front().enqueued_ms;
    if (sojourn_ms < 0) sojourn_ms = 0;
    out = std::move(lane.front());
    lane.pop_front();
    if (&lane == &m_shared) m_shared_bytes -= out.data.size();
    return true;
}

void CDeOutboundQueue::clear ()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_critical.clear();
    m_shared.clear();
    m_shared_bytes = 0;
}

void CDeOutboundQueue::setConfig (const DeOutboundConfig& cfg)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_cfg = cfg;
}

DeOutboundConfig CDeOutboundQueue::config () const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_cfg;
}

size_t CDeOutboundQueue::size () const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_critical.size() + m_shared.size();
}

size_t CDeOutboundQueue::criticalSize () const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_critical.size();
}

size_t CDeOutboundQueue::bytes () const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_shared_bytes;
}

int64_t CDeOutboundQueue::dropped (const DeOutClass cls) const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_dropped[(int) cls];
}

int64_t CDeOutboundQueue::coalesced () const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_coalesced;
}

int64_t CDeOutboundQueue::deduped () const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_deduped;
}

int64_t CDeOutboundQueue::headAge (const int64_t now_ms) const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    const std::deque<DeOutEntry>& lane = m_critical.empty() ? m_shared : m_critical;
    if (lane.empty()) return 0;
    const int64_t age = now_ms - lane.front().enqueued_ms;
    return age > 0 ? age : 0;
}


// -------------------------------------------------------------- meter

CDeCongestionMeter::CDeCongestionMeter (const DeOutboundConfig& cfg)
    : m_cfg(cfg)
{
}

void CDeCongestionMeter::reset ()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_level = 0;
    m_below_since_ms = -1;
    m_last_fill = 0;
    m_last_sojourn = 0;
    m_writes.clear();
}

void CDeCongestionMeter::setConfig (const DeOutboundConfig& cfg)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_cfg = cfg;
}

void CDeCongestionMeter::noteWrite (const int64_t now_ms, const int64_t sojourn_ms)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    while (!m_writes.empty() &&
           now_ms - m_writes.front().first > m_cfg.window_ms)
        m_writes.pop_front();
    m_writes.emplace_back(now_ms, sojourn_ms);
}

int CDeCongestionMeter::update (const int64_t now_ms, const double fill_pct,
                                const int64_t head_age_ms)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    while (!m_writes.empty() &&
           now_ms - m_writes.front().first > m_cfg.window_ms)
        m_writes.pop_front();

    int64_t sojourn = head_age_ms;
    if (!m_writes.empty())
    {
        sojourn = m_writes.front().second;
        for (const auto& w : m_writes)
            if (w.second < sojourn) sojourn = w.second;
    }
    m_last_fill = fill_pct;
    m_last_sojourn = sojourn;

    const int raw = std::max(band(fill_pct, m_cfg.level_fill_pct),
                             band(sojourn, m_cfg.level_sojourn_ms));
    if (raw >= m_level)
    {
        m_level = raw;
        m_below_since_ms = -1;
    }
    else
    {
        if (m_below_since_ms < 0) m_below_since_ms = now_ms;
        if (now_ms - m_below_since_ms >= m_cfg.down_after_ms[m_level])
        {
            --m_level;
            m_below_since_ms = now_ms;
        }
    }
    return m_level;
}

int CDeCongestionMeter::level () const
{
    return m_level;
}

double CDeCongestionMeter::lastFillPct () const
{
    return m_last_fill;
}

int64_t CDeCongestionMeter::lastSojournMs () const
{
    return m_last_sojourn;
}

int CDeCongestionMeter::band (const double x, const double arr[4])
{
    int i = 0;
    for (int k = 1; k < 4; ++k)
        if (x >= arr[k]) i = k;
    return i;
}

int CDeCongestionMeter::band (const int64_t x, const int64_t arr[4])
{
    int i = 0;
    for (int k = 1; k < 4; ++k)
        if (x >= arr[k]) i = k;
    return i;
}
