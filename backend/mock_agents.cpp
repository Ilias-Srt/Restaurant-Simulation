#include "mock_agents.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <queue>
#include <regex>
#include <sstream>

namespace rs {

namespace {

constexpr double kGridRes = 0.25; // 64 x 48 grid over 16 m x 12 m
constexpr int    kGridW   = 64;
constexpr int    kGridH   = 48;

std::string to_lower_de(std::string_view input) {
    std::string out;
    out.reserve(input.size());
    for (std::size_t i = 0; i < input.size(); ++i) {
        const auto c = static_cast<unsigned char>(input[i]);
        if (c == 0xC3 && i + 1 < input.size()) {
            const auto n = static_cast<unsigned char>(input[i + 1]);
            if (n == 0x84) { out.push_back(static_cast<char>(0xC3)); out.push_back(static_cast<char>(0xA4)); ++i; continue; } // Ä
            if (n == 0x96) { out.push_back(static_cast<char>(0xC3)); out.push_back(static_cast<char>(0xB6)); ++i; continue; } // Ö
            if (n == 0x9C) { out.push_back(static_cast<char>(0xC3)); out.push_back(static_cast<char>(0xBC)); ++i; continue; } // Ü
        }
        out.push_back(static_cast<char>(std::tolower(c)));
    }
    return detail::trim_copy(out);
}

bool contains_any(const std::string& hay, std::initializer_list<const char*> needles) {
    for (const char* n : needles) {
        if (hay.find(n) != std::string::npos) return true;
    }
    return false;
}

double lookup_dist(const DistanceMatrix& dm, const std::string& a, const std::string& b) {
    if (a == b) return 0.0;
    const auto it_a = dm.between_locations.find(a);
    if (it_a != dm.between_locations.end()) {
        const auto it_b = it_a->second.find(b);
        if (it_b != it_a->second.end()) return it_b->second;
    }
    return 10.0;
}

double lookup_from_robot(const DistanceMatrix& dm, const std::string& loc) {
    const auto it = dm.from_robot.find(loc);
    return it != dm.from_robot.end() ? it->second : 10.0;
}

// Classify physical sensor tags for any free German item name
std::vector<PhysicsTag> infer_tags_from_item_name(const std::string& name) {
    const std::string low = to_lower_de(name);
    std::vector<PhysicsTag> tags;
    auto add = [&](PhysicsTag t) {
        if (std::find(tags.begin(), tags.end(), t) == tags.end()) tags.push_back(t);
    };

    if (contains_any(low, {"suppe", "brühe", "bruehe", "eintopf", "kaffee", "eiskaffee",
                           "tee", "cappuccino", "kakao", "espresso", "punsch"})) {
        add(PhysicsTag::TIME_CRITICAL);
        add(PhysicsTag::SPILL_SENSITIVE);
    }
    if (contains_any(low, {"glas", "gläser", "glaeser", "wasser", "saft", "bier", "wein",
                           "cola", "drink", "cocktail", "getränk", "getraenk", "limo",
                           "champagner", "sekt", "randvoll", "flüssig", "fluessig"})) {
        add(PhysicsTag::SPILL_SENSITIVE);
    }
    if (contains_any(low, {"heiß", "heiss", "warm", "steak", "pizza", "pasta", "schnitzel",
                           "burger", "pommes", "braten", "fisch", "eis", "sorbet", "eisbecher",
                           "tiramisu", "soufflé", "souffle", "lasagne", "curry", "ramen"})) {
        add(PhysicsTag::TIME_CRITICAL);
    }
    if (contains_any(low, {"geschirr", "teller", "stapel", "porzellan", "schwer", "kiste",
                           "flaschen", "tablett", "tortenplatte", "zerbrechlich", "schüssel", "schuessel"})) {
        add(PhysicsTag::FRAGILE_HEAVY);
    }
    if (tags.empty()) {
        add(PhysicsTag::STANDARD);
    }
    return tags;
}

std::string capitalize_first(std::string s) {
    if (!s.empty() && static_cast<unsigned char>(s[0]) < 128) {
        s[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(s[0])));
    }
    return s;
}

// Extract a reasonable dynamic item name from a German command clause
std::string extract_item_name(const std::string& original_clause, const std::string& lower_clause) {
    // 1. Check well-known multi-word and single-word food/service items first for crisp naming
    struct KnownItem {
        const char* needle;
        const char* display;
    };
    static constexpr std::array<KnownItem, 22> kKnown = {{
        {"heiße suppe", "Heiße Suppe"},
        {"heisse suppe", "Heiße Suppe"},
        {"randvolle gläser", "Randvolle Gläser"},
        {"randvolle glaeser", "Randvolle Gläser"},
        {"volle gläser", "Volle Gläser"},
        {"volle glaeser", "Volle Gläser"},
        {"geschirrstapel", "Geschirrstapel"},
        {"tellerstapel", "Tellerstapel"},
        {"eiskaffee", "Eiskaffee"},
        {"eisbecher", "Eisbecher"},
        {"cappuccino", "Cappuccino"},
        {"espresso", "Espresso"},
        {"schnitzel", "Schnitzel"},
        {"tiramisu", "Tiramisu"},
        {"suppe", "Suppe"},
        {"steak", "Steak"},
        {"pizza", "Pizza"},
        {"pasta", "Pasta"},
        {"salat", "Salat"},
        {"kaffee", "Kaffee"},
        {"geschirr", "Geschirr"},
        {"gläser", "Gläser"}
    }};

    for (const auto& k : kKnown) {
        if (lower_clause.find(k.needle) != std::string::npos) {
            return k.display;
        }
    }

    // 2. Regex extraction after German verbs/articles: "bring(e) (bitte) (sofort) (das/die/den/ein/eine/einen) <ITEM> (aus/von/zu/an/in)"
    static const std::regex re_item(
        R"((?:bring(?:e)?|hol(?:e)?|liefer(?:e)?|trag(?:e)?|servier(?:e)?|nimm)\s+(?:bitte\s+)?(?:sofort\s+|schnell\s+|dringend\s+|noch\s+|mal\s+)*(?:das|die|den|dem|ein|eine|einen)?\s*([A-Za-zÄÖÜäöüß][A-Za-zÄÖÜäöüß0-9\- ]{1,36}?)(?:\s+(?:aus|von|vom|zu|zum|zur|an|auf|in|für|fuer)\b|$))",
        std::regex::icase);

    std::smatch m;
    if (std::regex_search(original_clause, m, re_item) && m.size() >= 2) {
        std::string extracted = detail::trim_copy(m[1].str());
        // Strip leading stray adverbs if any
        for (const char* prefix : {"sofort ", "schnell ", "dringend ", "bitte ", "noch ", "mal ", "das ", "die ", "den ", "ein ", "eine ", "einen "}) {
            const std::string low_e = to_lower_de(extracted);
            if (low_e.rfind(prefix, 0) == 0) {
                extracted = detail::trim_copy(extracted.substr(std::strlen(prefix)));
            }
        }
        if (!extracted.empty() && to_lower_de(extracted).find("tisch") == std::string::npos &&
            to_lower_de(extracted).find("küche") == std::string::npos &&
            to_lower_de(extracted).find("kueche") == std::string::npos) {
            return capitalize_first(extracted);
        }
    }

    return "Bestellung";
}

Priority detect_priority(const std::string& lower_clause) {
    if (contains_any(lower_clause, {"sofort", "eilig", "dringend", "schnell", "eilauftrag", "priorität", "prioritaet", "heiß", "heiss", "schmilzt"})) {
        return Priority::HIGH;
    }
    if (contains_any(lower_clause, {"irgendwann", "zwischendurch", "später", "spaeter", "danach noch", "nebenbei", "wenn zeit", "niedrig"})) {
        return Priority::LOW;
    }
    return Priority::NORMAL;
}

std::string detect_service_label(const std::string& lower_clause) {
    if (contains_any(lower_clause, {"tischdecke", "decke wechseln"})) return "Tischdecke wechseln";
    if (contains_any(lower_clause, {"abwisch", "wisch"}))             return "Tisch abwischen";
    if (contains_any(lower_clause, {"reinig", "putz", "sauber"}))     return "Tisch reinigen";
    if (contains_any(lower_clause, {"deck", "eindeck"}))              return "Tisch eindecken";
    if (contains_any(lower_clause, {"kerze"}))                        return "Kerze anzünden";
    if (contains_any(lower_clause, {"serviette", "besteck"}))         return "Besteck nachlegen";
    if (contains_any(lower_clause, {"aufräum", "aufraeum"}))          return "Tisch aufräumen";
    return "";
}

struct ParsedTask {
    enum class Kind { DELIVERY, SERVICE, GOTO };
    Kind                    kind     = Kind::GOTO;
    Priority                priority = Priority::NORMAL;
    std::string             pickup_loc;
    std::string             target_loc;
    std::string             item_name;
    std::vector<PhysicsTag> tags;
    std::string             service_desc;
};

// Optimize order of independent tasks using Priority + DistanceMatrix (exact DP / permutation search for <= 6 tasks)
std::vector<ParsedTask> optimize_task_order(
    const std::vector<ParsedTask>& tasks,
    const DistanceMatrix& dm)
{
    if (tasks.size() <= 1) return tasks;

    // Partition by priority bucket: HIGH -> NORMAL -> LOW
    std::array<std::vector<ParsedTask>, 3> buckets;
    for (const auto& t : tasks) {
        if (t.priority == Priority::HIGH)        buckets[0].push_back(t);
        else if (t.priority == Priority::NORMAL) buckets[1].push_back(t);
        else                                     buckets[2].push_back(t);
    }

    std::vector<ParsedTask> ordered;
    std::string current_loc; // empty means use dm.from_robot

    auto entry_loc = [](const ParsedTask& t) -> const std::string& {
        return (t.kind == ParsedTask::Kind::DELIVERY && !t.pickup_loc.empty()) ? t.pickup_loc : t.target_loc;
    };
    auto exit_loc = [](const ParsedTask& t) -> const std::string& {
        return t.target_loc;
    };

    for (auto& bucket : buckets) {
        if (bucket.empty()) continue;

        if (bucket.size() <= 6) {
            std::vector<std::size_t> perm(bucket.size());
            for (std::size_t i = 0; i < perm.size(); ++i) perm[i] = i;

            std::vector<std::size_t> best_perm = perm;
            double best_cost = std::numeric_limits<double>::infinity();

            do {
                double cost = 0.0;
                std::string loc = current_loc;
                for (std::size_t idx : perm) {
                    const auto& t = bucket[idx];
                    const std::string& start_l = entry_loc(t);
                    cost += loc.empty() ? lookup_from_robot(dm, start_l) : lookup_dist(dm, loc, start_l);
                    if (t.kind == ParsedTask::Kind::DELIVERY && !t.pickup_loc.empty()) {
                        cost += lookup_dist(dm, t.pickup_loc, t.target_loc);
                    }
                    loc = exit_loc(t);
                }
                if (cost < best_cost - 1e-6) {
                    best_cost = cost;
                    best_perm = perm;
                }
            } while (std::next_permutation(perm.begin(), perm.end()));

            for (std::size_t idx : best_perm) {
                ordered.push_back(bucket[idx]);
                current_loc = exit_loc(bucket[idx]);
            }
        } else {
            // Greedy nearest-neighbor fallback for > 6 tasks in one bucket
            std::vector<bool> used(bucket.size(), false);
            for (std::size_t step = 0; step < bucket.size(); ++step) {
                std::size_t best_i = 0;
                double best_d = std::numeric_limits<double>::infinity();
                for (std::size_t i = 0; i < bucket.size(); ++i) {
                    if (used[i]) continue;
                    const std::string& start_l = entry_loc(bucket[i]);
                    const double d = current_loc.empty()
                        ? lookup_from_robot(dm, start_l)
                        : lookup_dist(dm, current_loc, start_l);
                    if (d < best_d) {
                        best_d = d;
                        best_i = i;
                    }
                }
                used[best_i] = true;
                ordered.push_back(bucket[best_i]);
                current_loc = exit_loc(bucket[best_i]);
            }
        }
    }

    return ordered;
}

nlohmann::json tasks_to_mission_json(const std::vector<ParsedTask>& tasks) {
    nlohmann::json steps = nlohmann::json::array();
    std::string last_loc;

    auto push_goto = [&](const std::string& target, Priority prio) {
        if (target != last_loc) {
            steps.push_back({
                {"action", "GOTO"},
                {"target_id", target},
                {"priority", to_string(prio)}
            });
            last_loc = target;
        }
    };

    for (const auto& t : tasks) {
        if (t.kind == ParsedTask::Kind::DELIVERY) {
            push_goto(t.pickup_loc, t.priority);
            nlohmann::json tags_j = nlohmann::json::array();
            for (auto tag : t.tags) tags_j.push_back(to_string(tag));
            steps.push_back({
                {"action", "PICKUP"},
                {"target_id", t.pickup_loc},
                {"priority", to_string(t.priority)},
                {"item_name", t.item_name},
                {"inferred_physics_tags", tags_j}
            });
            push_goto(t.target_loc, t.priority);
            steps.push_back({
                {"action", "DELIVER"},
                {"target_id", t.target_loc},
                {"priority", to_string(t.priority)},
                {"item_name", t.item_name}
            });
        } else if (t.kind == ParsedTask::Kind::SERVICE) {
            push_goto(t.target_loc, t.priority);
            steps.push_back({
                {"action", "SERVICE"},
                {"target_id", t.target_loc},
                {"priority", to_string(t.priority)},
                {"service_description", t.service_desc},
                {"dwell_time_s", constants::DEFAULT_SERVICE_DWELL_S}
            });
        } else {
            push_goto(t.target_loc, t.priority);
        }
    }

    return nlohmann::json{
        {"status", "PLANNABLE"},
        {"error_code", "NONE"},
        {"steps", steps}
    };
}

// =============================================================================
// 2D Grid A* Helpers
// =============================================================================

struct GridCell {
    int gx = 0;
    int gy = 0;
};

Vec2 cell_to_world(int gx, int gy) {
    return Vec2{(static_cast<double>(gx) + 0.5) * kGridRes,
                (static_cast<double>(gy) + 0.5) * kGridRes};
}

GridCell world_to_cell(const Vec2& p) {
    return GridCell{
        std::clamp(static_cast<int>(std::floor(p.x / kGridRes)), 0, kGridW - 1),
        std::clamp(static_cast<int>(std::floor(p.y / kGridRes)), 0, kGridH - 1)
    };
}

bool segment_is_clear(
    const Vec2& a,
    const Vec2& b,
    const StaticMap& map,
    const std::vector<Person>& visible_persons,
    double table_margin,
    double person_margin)
{
    if (Guardrail::point_to_wall_clearance(a, map.world_width, map.world_height) < table_margin ||
        Guardrail::point_to_wall_clearance(b, map.world_width, map.world_height) < table_margin) {
        return false;
    }
    for (const auto& t : map.tables) {
        if (Guardrail::segment_to_rect_distance(a, b, t.to_rect()) < table_margin) {
            return false;
        }
    }
    for (const auto& p : visible_persons) {
        if (Guardrail::point_to_segment_distance(p.position(), a, b) < person_margin) {
            return false;
        }
    }
    return true;
}

} // namespace

// =============================================================================
// Mock Supervisor: Strict Anti-Chatbot + German NLP + Distance Optimization
// =============================================================================

nlohmann::json MockAgentBackend::generate_supervisor_json(
    const std::string& user_command,
    const WorldPerception& perception)
{
    const std::string trimmed = detail::trim_copy(user_command);
    if (trimmed.empty()) {
        return nlohmann::json{{"status", "UNPLANNABLE"}, {"error_code", "UNINTELLIGIBLE"}, {"steps", nlohmann::json::array()}};
    }

    const std::string lower = to_lower_de(trimmed);

    // 1. Check for explicitly invalid table numbers (e.g. "Tisch 7", "Tisch 0", "Tisch 99")
    static const std::regex re_table(R"(tisch\s*(\d+))", std::regex::icase);
    bool has_invalid_table = false;
    for (std::sregex_iterator it(lower.begin(), lower.end(), re_table), end; it != end; ++it) {
        const int num = std::stoi((*it)[1].str());
        if (num < 1 || num > 6) {
            has_invalid_table = true;
        }
    }
    if (has_invalid_table) {
        return nlohmann::json{{"status", "UNPLANNABLE"}, {"error_code", "INVALID_TARGET"}, {"steps", nlohmann::json::array()}};
    }

    // 2. Strict Scope-Guardrail: check for restaurant domain relevance (Anti-Chatbot)
    const bool has_table_or_kitchen =
        std::regex_search(lower, re_table) ||
        contains_any(lower, {"küche", "kueche"});
    const bool has_robot_verb = contains_any(lower, {
        "bring", "hol", "fahr", "geh", "liefer", "räum", "raeum", "wisch",
        "putz", "reinig", "deck", "servier", "trag", "nimm", "wechsel", "tischdecke", "besteck", "kerze"
    });
    const bool obvious_off_topic = contains_any(lower, {
        "was ist", "wie viel", "wieviel", "rechne", "wetter", "witz", "wer bist",
        "hauptstadt", "erzähl", "erzaehl", "gedicht", "hallo", "guten tag", "wie geht",
        "10 mal 10", "mal ", "plus ", "minus ", "geteilt", "python", "code"
    });

    if (!has_table_or_kitchen) {
        if (obvious_off_topic || !has_robot_verb) {
            return nlohmann::json{
                {"status", "UNPLANNABLE"},
                {"error_code", obvious_off_topic ? "OFF_TOPIC" : "UNINTELLIGIBLE"},
                {"steps", nlohmann::json::array()}
            };
        }
        return nlohmann::json{{"status", "UNPLANNABLE"}, {"error_code", "INVALID_TARGET"}, {"steps", nlohmann::json::array()}};
    }

    // 3. Split multi-task commands into clauses on ',', ';', '.', " und danach ", " danach ", " außerdem "
    std::vector<std::string> clauses;
    {
        static const std::regex re_split(R"(\s*(?:,|;|\.|(?:\bund\s+(?:danach|außerdem|ausserdem|später|spaeter))|(?:\bdanach\b)|(?:\baußerdem\b)|(?:\bausserdem\b))\s*)", std::regex::icase);
        std::sregex_token_iterator it(trimmed.begin(), trimmed.end(), re_split, -1);
        std::sregex_token_iterator end;
        for (; it != end; ++it) {
            const std::string c = detail::trim_copy(it->str());
            if (!c.empty()) clauses.push_back(c);
        }
        if (clauses.empty()) clauses.push_back(trimmed);
    }

    std::vector<ParsedTask> parsed_tasks;
    for (const auto& clause : clauses) {
        const std::string low = to_lower_de(clause);

        // Extract all mentioned locations in order of appearance
        struct LocHit { std::size_t pos; std::string id; };
        std::vector<LocHit> hits;
        for (std::sregex_iterator it(low.begin(), low.end(), re_table), end; it != end; ++it) {
            const int num = std::stoi((*it)[1].str());
            if (num >= 1 && num <= 6) {
                hits.push_back({static_cast<std::size_t>(it->position()), "table_" + std::to_string(num)});
            }
        }
        for (const char* kword : {"küche", "kueche"}) {
            std::size_t pos = low.find(kword);
            while (pos != std::string::npos) {
                hits.push_back({pos, "kitchen"});
                pos = low.find(kword, pos + 5);
            }
        }
        std::sort(hits.begin(), hits.end(), [](const LocHit& a, const LocHit& b) { return a.pos < b.pos; });
        if (hits.empty()) continue;

        const Priority prio = detect_priority(low);
        const std::string svc_label = detect_service_label(low);

        // Case A: SERVICE clause (e.g. "wisch Tisch 1 und Tisch 2 ab" or "Tischdecke an Tisch 4 wechseln")
        if (!svc_label.empty()) {
            for (const auto& h : hits) {
                if (h.id == "kitchen") continue;
                ParsedTask t;
                t.kind         = ParsedTask::Kind::SERVICE;
                t.priority     = prio;
                t.target_loc   = h.id;
                t.service_desc = svc_label;
                parsed_tasks.push_back(std::move(t));
            }
            continue;
        }

        // Case B: Clear-dishes / return-to-kitchen ("räum Tisch 2 ab", "hol das Geschirr von Tisch 2")
        const bool is_clear_table = contains_any(low, {"abräum", "abraeum", "geschirr", "teller", "leere gläser", "leere glaeser"}) &&
                                    !contains_any(low, {"aus der küche", "aus der kueche"});
        if (is_clear_table) {
            const std::string item = extract_item_name(clause, low);
            for (const auto& h : hits) {
                if (h.id == "kitchen") continue;
                ParsedTask t;
                t.kind       = ParsedTask::Kind::DELIVERY;
                t.priority   = prio;
                t.pickup_loc = h.id;
                t.target_loc = "kitchen";
                t.item_name  = (item == "Bestellung") ? "Geschirrstapel" : item;
                t.tags       = infer_tags_from_item_name(t.item_name);
                parsed_tasks.push_back(std::move(t));
            }
            continue;
        }

        // Case C: Delivery clause ("bring ... aus der Küche zu Tisch 4", "hol ... von Tisch 2 in die Küche", "bring das Steak zu Tisch 4")
        const bool is_delivery = contains_any(low, {"bring", "hol", "liefer", "servier", "trag", "nimm"});
        if (is_delivery) {
            std::string pickup_loc;
            std::string target_loc;

            if (hits.size() >= 2) {
                // Check if wording is "zu Tisch X aus der Küche" vs "aus der Küche zu Tisch X"
                const std::size_t pos_from = std::min(low.find("aus "), low.find("von "));
                const std::size_t pos_to   = std::min({low.find("zu "), low.find("zum "), low.find("zur "),
                                                       low.find("an "), low.find("für "), low.find("fuer "),
                                                       low.find("in die")});
                if (pos_from != std::string::npos && pos_to != std::string::npos && pos_to < pos_from) {
                    target_loc = hits[0].id;
                    pickup_loc = hits[1].id;
                } else {
                    pickup_loc = hits[0].id;
                    target_loc = hits[1].id;
                }
            } else {
                // Only one location mentioned: e.g. "Bring das Steak zu Tisch 4" -> default pickup kitchen
                // or "Hol den Eiskaffee von Tisch 2" -> pickup table_2, deliver kitchen
                if (contains_any(low, {"von tisch", "vom tisch"})) {
                    pickup_loc = hits[0].id;
                    target_loc = "kitchen";
                } else if (hits[0].id != "kitchen") {
                    pickup_loc = "kitchen";
                    target_loc = hits[0].id;
                } else {
                    ParsedTask g;
                    g.kind       = ParsedTask::Kind::GOTO;
                    g.priority   = prio;
                    g.target_loc = "kitchen";
                    parsed_tasks.push_back(std::move(g));
                    continue;
                }
            }

            ParsedTask t;
            t.kind       = ParsedTask::Kind::DELIVERY;
            t.priority   = prio;
            t.pickup_loc = pickup_loc;
            t.target_loc = target_loc;
            t.item_name  = extract_item_name(clause, low);
            t.tags       = infer_tags_from_item_name(t.item_name);
            parsed_tasks.push_back(std::move(t));
            continue;
        }

        // Case D: Pure navigation ("fahr zu Tisch 3", "geh in die Küche", "fahr zu Tisch 1, 2 und 3")
        for (const auto& h : hits) {
            ParsedTask g;
            g.kind       = ParsedTask::Kind::GOTO;
            g.priority   = prio;
            g.target_loc = h.id;
            parsed_tasks.push_back(std::move(g));
        }
    }

    if (parsed_tasks.empty()) {
        return nlohmann::json{{"status", "UNPLANNABLE"}, {"error_code", "UNINTELLIGIBLE"}, {"steps", nlohmann::json::array()}};
    }

    const auto optimized = optimize_task_order(parsed_tasks, perception.distance_matrix);
    return tasks_to_mission_json(optimized);
}

nlohmann::json MockAgentBackend::generate_demo_supervisor_json(const WorldPerception& perception) {
    // Showcase mission:
    //   1. Urgent delivery of "Heiße Suppe" from kitchen -> table_1 (HIGH priority)
    //   2. Two LOW-priority SERVICE tasks at table_2 and table_3
    // Using the DistanceMatrix, after delivering at table_1 the optimizer chooses:
    //   table_1 -> table_3 (4.00 m) -> table_2 (6.80 m) = 10.80 m
    //   instead of table_1 -> table_2 (5.50 m) -> table_3 (6.80 m) = 12.30 m!
    std::vector<ParsedTask> demo_tasks;

    ParsedTask soup;
    soup.kind       = ParsedTask::Kind::DELIVERY;
    soup.priority   = Priority::HIGH;
    soup.pickup_loc = "kitchen";
    soup.target_loc = "table_1";
    soup.item_name  = "Heiße Suppe";
    soup.tags       = {PhysicsTag::TIME_CRITICAL, PhysicsTag::SPILL_SENSITIVE};
    demo_tasks.push_back(std::move(soup));

    // Deliberately supplied in suboptimal order (2 before 3) so DistanceMatrix visibly reorders 1 -> 3 -> 2!
    ParsedTask wipe2;
    wipe2.kind         = ParsedTask::Kind::SERVICE;
    wipe2.priority     = Priority::LOW;
    wipe2.target_loc   = "table_2";
    wipe2.service_desc = "Tisch abwischen";
    demo_tasks.push_back(std::move(wipe2));

    ParsedTask wipe3;
    wipe3.kind         = ParsedTask::Kind::SERVICE;
    wipe3.priority     = Priority::LOW;
    wipe3.target_loc   = "table_3";
    wipe3.service_desc = "Tischdecke wechseln";
    demo_tasks.push_back(std::move(wipe3));

    const auto optimized = optimize_task_order(demo_tasks, perception.distance_matrix);
    return tasks_to_mission_json(optimized);
}

std::string MockAgentBackend::evaluate_cargo_sensor_event(
    MissionPlan& mission,
    int completed_pickup_index,
    const CargoItem& sensed_item)
{
    const bool is_urgent = sensed_item.has_tag(PhysicsTag::TIME_CRITICAL);
    const bool is_spill  = sensed_item.has_tag(PhysicsTag::SPILL_SENSITIVE);
    const bool is_frag   = sensed_item.has_tag(PhysicsTag::FRAGILE_HEAVY);

    bool raised_priority = false;
    if (is_urgent) {
        // Elevate matching upcoming GOTO + DELIVER steps for this item to HIGH priority
        for (int i = completed_pickup_index + 1; i < static_cast<int>(mission.steps.size()); ++i) {
            auto& st = mission.steps[static_cast<std::size_t>(i)];
            if (st.state != StepState::PENDING) continue;
            if (st.action == MissionActionType::DELIVER &&
                (st.item_name == sensed_item.name ||
                 (!sensed_item.destination.empty() && st.target_id == sensed_item.destination)))
            {
                if (st.priority != Priority::HIGH) {
                    st.priority     = Priority::HIGH;
                    raised_priority = true;
                }
                if (i > completed_pickup_index + 1) {
                    auto& prev = mission.steps[static_cast<std::size_t>(i - 1)];
                    if (prev.action == MissionActionType::GOTO && prev.target_id == st.target_id &&
                        prev.priority != Priority::HIGH) {
                        prev.priority   = Priority::HIGH;
                        raised_priority = true;
                    }
                }
                break;
            }
        }
    }

    if (raised_priority) {
        mission.revision += 1;
    }

    std::ostringstream msg;
    msg << "Supervisor reagiert auf Tablett-Sensor ('" << sensed_item.name << "'): ";
    if (is_urgent && is_spill) {
        msg << "TIME_CRITICAL -> Priorität HIGH bestätigt, aber SPILL_SENSITIVE aktiviert Vorsichtsmodus (max. 0.40 m/s).";
    } else if (is_spill) {
        msg << "SPILL_SENSITIVE erkannt -> Vorsichtsmodus (max. 0.40 m/s).";
    } else if (is_frag) {
        msg << "FRAGILE_HEAVY erkannt -> reduziertes Tempo (max. 0.60 m/s).";
    } else if (is_urgent) {
        msg << "TIME_CRITICAL erkannt -> Lieferpriorität auf HIGH gesetzt (bis 1.50 m/s bei freiem Weg).";
    } else {
        msg << "STANDARD-Ladung erkannt -> Normalbetrieb (max. 1.20 m/s).";
    }
    return msg.str();
}

// =============================================================================
// Mock Planner: Receding-Horizon (~1.25 m) 2D Grid A* + Smoothing
// =============================================================================

namespace {

// Clips a smoothed waypoint polyline starting at robot_pos to at most `horizon_m` ahead.
// If the remaining total path length is <= horizon_m + 0.45 m, snaps directly to the final goal.
std::vector<Vec2> clip_path_to_horizon(
    const Vec2& robot_pos,
    const std::vector<Vec2>& full_waypoints,
    double horizon_m)
{
    if (full_waypoints.empty() || horizon_m <= 0.0) {
        return full_waypoints;
    }

    double total_len = 0.0;
    Vec2 prev = robot_pos;
    for (const auto& wp : full_waypoints) {
        total_len += prev.distance_to(wp);
        prev = wp;
    }

    if (total_len <= horizon_m + 0.45) {
        return full_waypoints;
    }

    std::vector<Vec2> clipped;
    double accum = 0.0;
    prev = robot_pos;
    for (const auto& wp : full_waypoints) {
        const double seg = prev.distance_to(wp);
        if (accum + seg >= horizon_m) {
            const double need = horizon_m - accum;
            const double t    = (seg > 1e-6) ? std::clamp(need / seg, 0.0, 1.0) : 1.0;
            const Vec2 pt{
                std::round((prev.x + (wp.x - prev.x) * t) * 100.0) / 100.0,
                std::round((prev.y + (wp.y - prev.y) * t) * 100.0) / 100.0
            };
            if (clipped.empty() || clipped.back().distance_to(pt) > 0.05) {
                clipped.push_back(pt);
            }
            return clipped;
        }
        clipped.push_back(wp);
        accum += seg;
        prev = wp;
    }
    return clipped;
}

} // namespace

std::vector<Vec2> MockAgentBackend::compute_local_horizon_waypoints(
    const MissionStep& step,
    const WorldPerception& perception,
    double horizon_m,
    int attempt)
{
    const auto& map      = perception.static_map;
    const Vec2 robot_pos = perception.robot.position();

    const double extra_margin  = (attempt > 1) ? 0.08 : 0.0;
    const double wall_margin   = perception.robot.radius + 0.12 + extra_margin;
    const double table_margin  = perception.robot.radius + 0.12 + extra_margin;
    const double person_margin = constants::PERSON_MIN_SAFETY_DIST + 0.14 + extra_margin;

    auto is_valid_goal = [&](const Vec2& p) -> bool {
        if (Guardrail::point_to_wall_clearance(p, map.world_width, map.world_height) < wall_margin) {
            return false;
        }
        for (const auto& t : map.tables) {
            if (t.distance_to_edge(p) < table_margin) return false;
        }
        for (const auto& person : perception.visible_persons) {
            if (p.distance_to(person.position()) < person_margin) return false;
        }
        if (step.target_id == map.kitchen.id) {
            return map.kitchen.contains(p);
        }
        if (const Table* t = map.find_table(step.target_id)) {
            return t->distance_to_edge(p) <= constants::TABLE_INTERACT_DIST - 0.12;
        }
        return false;
    };

    std::optional<GridCell> goal_cell;
    double best_goal_dist = std::numeric_limits<double>::infinity();
    for (int gy = 0; gy < kGridH; ++gy) {
        for (int gx = 0; gx < kGridW; ++gx) {
            const Vec2 p = cell_to_world(gx, gy);
            if (!is_valid_goal(p)) continue;
            const double d = robot_pos.distance_to(p);
            if (d < best_goal_dist) {
                best_goal_dist = d;
                goal_cell      = GridCell{gx, gy};
            }
        }
    }
    if (!goal_cell) {
        return {};
    }

    const GridCell start_cell = world_to_cell(robot_pos);
    std::array<bool, kGridW * kGridH> blocked{};
    auto cell_index = [](int gx, int gy) { return gy * kGridW + gx; };

    for (int gy = 0; gy < kGridH; ++gy) {
        for (int gx = 0; gx < kGridW; ++gx) {
            const Vec2 p = cell_to_world(gx, gy);
            bool blk = false;
            if (Guardrail::point_to_wall_clearance(p, map.world_width, map.world_height) < wall_margin) {
                blk = true;
            }
            if (!blk) {
                for (const auto& t : map.tables) {
                    if (t.distance_to_edge(p) < table_margin) {
                        blk = true;
                        break;
                    }
                }
            }
            if (!blk) {
                for (const auto& person : perception.visible_persons) {
                    const double d_person = p.distance_to(person.position());
                    if (d_person < person_margin) {
                        const double r_dist = robot_pos.distance_to(person.position());
                        if (!(r_dist < constants::PERSON_MIN_SAFETY_DIST && d_person > r_dist + 0.15)) {
                            blk = true;
                            break;
                        }
                    }
                }
            }
            blocked[static_cast<std::size_t>(cell_index(gx, gy))] = blk;
        }
    }
    blocked[static_cast<std::size_t>(cell_index(start_cell.gx, start_cell.gy))] = false;
    blocked[static_cast<std::size_t>(cell_index(goal_cell->gx, goal_cell->gy))] = false;

    const int total_cells = kGridW * kGridH;
    std::vector<double> g_score(static_cast<std::size_t>(total_cells), std::numeric_limits<double>::infinity());
    std::vector<int>    came_from(static_cast<std::size_t>(total_cells), -1);

    struct Node {
        double f;
        int    idx;
        bool operator>(const Node& o) const { return f > o.f; }
    };
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;

    const int start_idx   = cell_index(start_cell.gx, start_cell.gy);
    const int goal_idx    = cell_index(goal_cell->gx, goal_cell->gy);
    const Vec2 goal_world = cell_to_world(goal_cell->gx, goal_cell->gy);

    auto heuristic = [&](int gx, int gy) {
        return cell_to_world(gx, gy).distance_to(goal_world);
    };

    g_score[static_cast<std::size_t>(start_idx)] = 0.0;
    open.push({heuristic(start_cell.gx, start_cell.gy), start_idx});

    static constexpr int kDirs[8][2] = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1}
    };

    bool found = false;
    while (!open.empty()) {
        const Node cur = open.top();
        open.pop();

        if (cur.idx == goal_idx) {
            found = true;
            break;
        }
        const int cx = cur.idx % kGridW;
        const int cy = cur.idx / kGridW;
        const double cur_g = g_score[static_cast<std::size_t>(cur.idx)];

        for (const auto& d : kDirs) {
            const int nx = cx + d[0];
            const int ny = cy + d[1];
            if (nx < 0 || nx >= kGridW || ny < 0 || ny >= kGridH) continue;
            const int nidx = cell_index(nx, ny);
            if (blocked[static_cast<std::size_t>(nidx)]) continue;

            if (d[0] != 0 && d[1] != 0) {
                if (blocked[static_cast<std::size_t>(cell_index(cx + d[0], cy))] ||
                    blocked[static_cast<std::size_t>(cell_index(cx, cy + d[1]))]) {
                    continue;
                }
            }

            const double step_cost = (d[0] != 0 && d[1] != 0) ? (kGridRes * 1.41421356) : kGridRes;
            const double cand_g    = cur_g + step_cost;
            if (cand_g < g_score[static_cast<std::size_t>(nidx)]) {
                g_score[static_cast<std::size_t>(nidx)]   = cand_g;
                came_from[static_cast<std::size_t>(nidx)] = cur.idx;
                open.push({cand_g + heuristic(nx, ny), nidx});
            }
        }
    }

    if (!found) {
        return {};
    }

    std::vector<Vec2> raw_path;
    for (int cur = goal_idx; cur != -1; cur = came_from[static_cast<std::size_t>(cur)]) {
        raw_path.push_back(cell_to_world(cur % kGridW, cur / kGridW));
        if (cur == start_idx) break;
    }
    std::reverse(raw_path.begin(), raw_path.end());
    raw_path.front() = robot_pos;

    std::vector<Vec2> smoothed;
    std::size_t anchor = 0;
    while (anchor + 1 < raw_path.size()) {
        std::size_t furthest = anchor + 1;
        for (std::size_t cand = raw_path.size() - 1; cand > anchor + 1; --cand) {
            if (segment_is_clear(raw_path[anchor], raw_path[cand], map,
                                 perception.visible_persons, table_margin, person_margin)) {
                furthest = cand;
                break;
            }
        }
        smoothed.push_back(Vec2{
            std::round(raw_path[furthest].x * 100.0) / 100.0,
            std::round(raw_path[furthest].y * 100.0) / 100.0
        });
        anchor = furthest;
    }
    if (smoothed.empty()) {
        smoothed.push_back(goal_world);
    }

    return clip_path_to_horizon(robot_pos, smoothed, horizon_m);
}

std::optional<ActionPlan> MockAgentBackend::plan_action(
    const MissionStep& step,
    const WorldPerception& perception,
    int attempt,
    const std::optional<GuardrailResult>& rejection_feedback,
    bool inject_demo_speed_violation)
{
    const Vec2 robot_pos = perception.robot.position();
    std::vector<Vec2> local_wps = compute_local_horizon_waypoints(
        step, perception, constants::LOCAL_PLAN_HORIZON_M, attempt);

    if (local_wps.empty()) {
        return std::nullopt;
    }

    // Compute safe cruising speed matching cargo physics AND person proximity along the local 1.25 m step
    double min_person_dist = std::numeric_limits<double>::infinity();
    Vec2 prev = robot_pos;
    for (const auto& wp : local_wps) {
        for (const auto& p : perception.visible_persons) {
            min_person_dist = std::min(min_person_dist, Guardrail::point_to_segment_distance(p.position(), prev, wp));
            min_person_dist = std::min(min_person_dist, robot_pos.distance_to(p.position()));
        }
        prev = wp;
    }

    const SpeedLimitInfo speed_info = Guardrail::compute_effective_speed_limit(
        perception.memory.tray,
        min_person_dist);

    double chosen_speed = speed_info.cruising_max_speed_mps;
    if (rejection_feedback && rejection_feedback->effective_max_speed_mps > 0.0) {
        chosen_speed = std::min(chosen_speed, rejection_feedback->effective_max_speed_mps);
    }

    // Deliberate showcase scenario: on Attempt 1 with SPILL_SENSITIVE cargo (e.g. Hot Soup),
    // simulate a naive planner that sees TIME_CRITICAL and proposes 1.40 m/s -> Guardrail REJECTS!
    if (inject_demo_speed_violation && attempt == 1 && speed_info.has_spill_sensitive) {
        chosen_speed = 1.40;
    }

    ActionPlan plan;
    plan.step_id          = step.step_id;
    plan.attempt          = attempt;
    plan.target_id        = step.target_id;
    plan.waypoints        = std::move(local_wps);
    plan.target_speed_mps = chosen_speed;
    plan.status           = ActionPlanStatus::PROPOSED;
    return plan;
}

} // namespace rs
