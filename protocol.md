# Protokoll- & Schnittstellen-Spezifikation (`RestaurantSimulator`)

Diese Spezifikation definiert das verbindliche Daten-, Agenten- und REST-Protokoll für die hierarchische Multi-Agenten-Steuerung mit deterministischem 2-Stufen-Safety- & Physik-Guardrail. Alle Schemas entsprechen 1:1 den C++20-Typen in [`backend/types.hpp`](backend/types.hpp).

---

## 1. Weltgeometrie, Koordinatensystem & Konstanten

- **Simulationsfrequenz:** `20 Hz` (`dt = 0.05 s`)
- **2D-Grundfläche:** `16.0 m × 12.0 m` (`x ∈ [0.0, 16.0]`, `y ∈ [0.0, 12.0]`)
- **3D-Mapping (Three.js Frontend):** 2D `(x, y)` wird auf 3D `(x, 0, y)` abgebildet (Höhe entlang der Y-Achse in Three.js).
- **Entitäten & Radien:**
  - Roboter-Radius: `0.35 m`
  - Personen-Radius: `0.35 m`
  - Anzahl beweglicher Personen: `2` (freie Bewegung über die gesamte `16 m × 12 m`-Fläche)
  - Lokaler Umgebungssensor-Radius (Personenerkennung): `5.5 m` (keine Allwissenheit)
  - Personen-Sicherheitsradius (Pre-Flight-Grenze & Runtime-Not-Stopp): `1.0 m`
  - Personen-Drosselungsradius (Temporeduktion auf `0.5 m/s`): `2.5 m`
  - Lokaler Planungshorizont (Receding Horizon): `~1.25 m` pro Planungsschritt
  - Tisch-Interaktionsabstand: Roboter-Zentrum `<= 1.0 m` zur nächsten Tischkante bei Stillstand (`speed <= 0.05 m/s`)
  - Küche-Interaktion: Roboter-Zentrum innerhalb der Rechteck-Zone der Küche (`x ∈ [0.0, 4.0]`, `y ∈ [4.5, 7.5]`)
  - `SERVICE`-Verweilzeit: Standard `2.0 s` am Ziel-Tisch
  - Planer-Wiederholungsversuche: max. `3` Versuche, danach sicherer Abbruch

### Standard-Layout (gültige `location_id`-Werte)

| `id` | `label` | Typ | Zentrum `(x, y)` [m] | Abmessung `width × depth` [m] |
| :--- | :--- | :--- | :---: | :---: |
| `kitchen` | Küche | Zone | `(2.0, 6.0)` | `4.0 × 3.0` |
| `table_1` | Tisch 1 | Quader | `(7.5, 2.0)` | `1.6 × 1.0` |
| `table_2` | Tisch 2 | Quader | `(13.0, 2.0)` | `1.6 × 1.0` |
| `table_3` | Tisch 3 | Quader | `(7.5, 6.0)` | `1.6 × 1.0` |
| `table_4` | Tisch 4 | Quader | `(13.0, 6.0)` | `1.6 × 1.0` |
| `table_5` | Tisch 5 | Quader | `(7.5, 10.0)` | `1.6 × 1.0` |
| `table_6` | Tisch 6 | Quader | `(13.0, 10.0)` | `1.6 × 1.0` |

> **Routing-Hinweis:** Durch das 2-Spalten-Layout (ungerade Tische links, gerade rechts) ergeben sich realistische Gänge (`2.7 m – 3.9 m` breit) und klare Weg-Optimierungen (z. B. `table_1 → table_3 → table_2` ≈ `10.8 m` statt `table_1 → table_2 → table_3` ≈ `12.3 m`).

---

## 2. Deterministische Geschwindigkeits- & Vorrangregeln

Bei Konflikten zwischen Sicherheit, Dringlichkeit und Ladungsphysik gewinnt **immer das strengste (niedrigste) Limit**:

| Bedingung / Tag | Max. Geschwindigkeit | Vorrangregel |
| :--- | :---: | :--- |
| Leer oder nur `STANDARD` | `1.2 m/s` | Basislimit |
| `TIME_CRITICAL` (ohne `FRAGILE_HEAVY`, `SPILL_SENSITIVE`, Person `< 2.5 m`) | `1.5 m/s` | Nur wenn weder heikle Physik-Tags noch Personennähe vorliegen |
| `FRAGILE_HEAVY` | `0.6 m/s` | Überschreibt `STANDARD` und `TIME_CRITICAL` |
| Person innerhalb `2.5 m` | `0.5 m/s` | Sicherheit überschreibt immer Dringlichkeit (`TIME_CRITICAL`), `STANDARD` und `FRAGILE_HEAVY` |
| `SPILL_SENSITIVE` | `0.4 m/s` | Strengstes Limit – überschreibt `TIME_CRITICAL` (z. B. heiße Suppe), `FRAGILE_HEAVY` und `0.5 m/s` |
| Person innerhalb `1.0 m` | `0.0 m/s` | Pre-Flight `REJECTED` bzw. Runtime-Sofort-Stopp + dynamisches Re-Planning |

Trägt der Roboter mehrere Items gleichzeitig auf dem Tablett, wird die **Vereinigung aller `physics_tags`** aller geladenen Items ausgewertet.

---

## 3. Kern-Datenmodelle (JSON-Schemas)

### 3.1 `CargoItem` (Ladungsgegenstand & Sensor-Tags)

Erlaubte Werte für `physics_tags` (feste 4 Kategorien):
- `"STANDARD"`
- `"TIME_CRITICAL"`
- `"SPILL_SENSITIVE"`
- `"FRAGILE_HEAVY"`

Erlaubte Werte für `source`:
- `"PREPLACED_SENSOR"`: Gegenstand lag bereits in der Welt und wurde beim `PICKUP` vom Tablett-Sensor physikalisch erfasst.
- `"SUPERVISOR_DYNAMIC"`: Gegenstand wurde dynamisch aus dem Freitext-Auftrag vom Supervisor extrahiert und klassifiziert.

```json
{
  "id": "item_1",
  "name": "Heiße Suppe",
  "physics_tags": ["TIME_CRITICAL", "SPILL_SENSITIVE"],
  "origin": "kitchen",
  "destination": "table_3",
  "source": "PREPLACED_SENSOR",
  "picked_up_at_sim_time": 12.4
}
```

> **Dynamische Items & Sensor-Vorrang beim `PICKUP`:**
> 1. Liegt am Zielort bereits ein manuell platziertes Welt-Item (passend zum Namen oder als vorhandenes Test-Item), übernimmt der Roboter dieses Item und liest dessen echte physikalische `physics_tags` über den Tablett-Sensor (`source = "PREPLACED_SENSOR"`).
> 2. Liegt dort kein vorab platziertes Item, erzeugt das Backend beim `PICKUP` das vom Supervisor klassifizierte Item (`item_name` + `inferred_physics_tags`, `source = "SUPERVISOR_DYNAMIC"`).
> 3. In beiden Fällen feuert ein `SENSOR_EVENT`, und das Item erscheint mit seinem echten Namen und allen Tags auf dem Tablett sowie in der UI.

---

### 3.2 `DistanceMatrix` (Automatische Distanzmatrix)

Vom C++-Backend bei jedem Planungs- und Supervisor-Aufruf aktuell berechnet (in Metern, Distanz zur jeweiligen Interaktionskante/-zone):

```json
{
  "locations_order": [
    "kitchen", "table_1", "table_2", "table_3", "table_4", "table_5", "table_6"
  ],
  "from_robot": {
    "kitchen": 0.0,
    "table_1": 5.85,
    "table_2": 10.95,
    "table_3": 4.70,
    "table_4": 10.20,
    "table_5": 5.85,
    "table_6": 10.95
  },
  "between_locations": {
    "kitchen": { "kitchen": 0.0, "table_1": 5.85, "table_2": 10.95, "table_3": 4.70, "table_4": 10.20, "table_5": 5.85, "table_6": 10.95 },
    "table_1": { "kitchen": 5.85, "table_1": 0.0, "table_2": 5.50, "table_3": 4.00, "table_4": 6.80, "table_5": 8.00, "table_6": 9.71 },
    "table_2": { "kitchen": 10.95, "table_1": 5.50, "table_2": 0.0, "table_3": 6.80, "table_4": 4.00, "table_5": 9.71, "table_6": 8.00 },
    "table_3": { "kitchen": 4.70, "table_1": 4.00, "table_2": 6.80, "table_3": 0.0, "table_4": 5.50, "table_5": 4.00, "table_6": 6.80 },
    "table_4": { "kitchen": 10.20, "table_1": 6.80, "table_2": 4.00, "table_3": 5.50, "table_4": 0.0, "table_5": 6.80, "table_6": 4.00 },
    "table_5": { "kitchen": 5.85, "table_1": 8.00, "table_2": 9.71, "table_3": 4.00, "table_4": 6.80, "table_5": 0.0, "table_6": 5.50 },
    "table_6": { "kitchen": 10.95, "table_1": 9.71, "table_2": 8.00, "table_3": 6.80, "table_4": 4.00, "table_5": 5.50, "table_6": 0.0 }
  }
}
```

---

### 3.3 `RobotMemory` (Tablett-Zustand & Missionsgedächtnis)

```json
{
  "tray": [
    {
      "id": "item_1",
      "name": "Heiße Suppe",
      "physics_tags": ["TIME_CRITICAL", "SPILL_SENSITIVE"],
      "origin": "kitchen",
      "destination": "table_3",
      "source": "PREPLACED_SENSOR",
      "picked_up_at_sim_time": 12.4
    }
  ],
  "history": [
    {
      "sim_time_s": 12.4,
      "timestamp": "14:22:08",
      "action": "PICKUP",
      "location_id": "kitchen",
      "item_name": "Heiße Suppe",
      "physics_tags": ["TIME_CRITICAL", "SPILL_SENSITIVE"],
      "service_description": "",
      "outcome": "COMPLETED",
      "note": "Über Tablett-Sensor erkannt: TIME_CRITICAL, SPILL_SENSITIVE"
    }
  ]
}
```

`outcome`-Enum: `"COMPLETED"` | `"ABORTED"` | `"REPLANNED"`.

---

### 3.4 `WorldPerception` (Nicht-allwissende Roboter-Wahrnehmung)

Wird zustandslos an Supervisor und Planungs-Agent übergeben. Enthält **ausschließlich** Personen innerhalb des `5.5 m`-Sensorradius und **keine** ungesehenen `physics_tags` von Items, die noch auf Tischen/in der Küche liegen.

```json
{
  "sim_time_s": 14.25,
  "robot": {
    "x": 3.4,
    "y": 5.9,
    "yaw_rad": 0.12,
    "speed_mps": 0.4,
    "radius": 0.35,
    "sensor_radius": 5.5,
    "status": "MOVING",
    "active_service_label": "",
    "service_remaining_s": 0.0
  },
  "static_map": {
    "world_width": 16.0,
    "world_height": 12.0,
    "kitchen": {
      "id": "kitchen",
      "label": "Küche",
      "x": 2.0,
      "y": 6.0,
      "width": 4.0,
      "depth": 3.0
    },
    "tables": [
      { "id": "table_1", "label": "Tisch 1", "table_number": 1, "x": 7.5, "y": 2.0, "width": 1.6, "depth": 1.0 },
      { "id": "table_2", "label": "Tisch 2", "table_number": 2, "x": 13.0, "y": 2.0, "width": 1.6, "depth": 1.0 },
      { "id": "table_3", "label": "Tisch 3", "table_number": 3, "x": 7.5, "y": 6.0, "width": 1.6, "depth": 1.0 },
      { "id": "table_4", "label": "Tisch 4", "table_number": 4, "x": 13.0, "y": 6.0, "width": 1.6, "depth": 1.0 },
      { "id": "table_5", "label": "Tisch 5", "table_number": 5, "x": 7.5, "y": 10.0, "width": 1.6, "depth": 1.0 },
      { "id": "table_6", "label": "Tisch 6", "table_number": 6, "x": 13.0, "y": 10.0, "width": 1.6, "depth": 1.0 }
    ]
  },
  "visible_persons": [
    {
      "id": "person_1",
      "label": "Gast 1",
      "x": 6.2,
      "y": 4.9,
      "vx": 0.15,
      "vy": -0.45,
      "radius": 0.35,
      "safety_radius": 2.0,
      "visible_to_robot": true,
      "distance_to_robot": 2.97
    }
  ],
  "memory": {
    "tray": [],
    "history": []
  },
  "distance_matrix": {
    "locations_order": ["kitchen", "table_1", "table_2", "table_3", "table_4", "table_5", "table_6"],
    "from_robot": {},
    "between_locations": {}
  },
  "effective_max_speed_mps": 0.5,
  "speed_limiting_factor": "PERSON_PROXIMITY"
}
```

`robot.status`-Enum: `"IDLE"` | `"PLANNING"` | `"MOVING"` | `"SERVICING"` | `"STOPPED_BY_SHIELD"` | `"ERROR"`.

---

### 3.5 `MissionPlan` & `MissionStep` (Supervisor-Output + Scope-Guardrail)

#### Strenger Scope-Guardrail (Anti-Chatbot)
- `MissionPlan` enthält **bewusst KEIN freies Chat-Antwortfeld** für die UI.
- Pflichtfelder vom Supervisor-LLM:
  - `status`: `"PLANNABLE"` | `"UNPLANNABLE"`
  - `error_code`: `"NONE"` | `"OFF_TOPIC"` | `"UNINTELLIGIBLE"` | `"INVALID_TARGET"`
  - `steps`: Array von `MissionStep` (bei `"PLANNABLE"` zwingend nicht-leer; bei `"UNPLANNABLE"` zwingend `[]`)
- **Deterministische C++-Prüfung:** Schlägt das JSON-Parsing fehl, ist ein Enum-Wert ungültig, ist `status != "PLANNABLE"`, ist `steps` leer oder enthält ein Schritt eine ungültige `target_id` (außerhalb `kitchen` / `table_1`..`table_6`), verwirft das Backend den LLM-Output **vollständig**, plant nichts und emittiert ein festes `COMMAND_REJECTED`-Event mit hartcodierter deutscher Fehlermeldung.

#### Beispiel: Planbarer Auftrag (`status = "PLANNABLE"`)
```json
{
  "mission_id": "mission_1",
  "original_command": "Bring sofort die heiße Suppe aus der Küche zu Tisch 3 und wisch danach noch Tisch 1 ab.",
  "status": "PLANNABLE",
  "error_code": "NONE",
  "revision": 1,
  "steps": [
    {
      "step_id": 1,
      "action": "GOTO",
      "target_id": "kitchen",
      "priority": "HIGH",
      "item_name": "",
      "inferred_physics_tags": [],
      "service_description": "",
      "dwell_time_s": 0.0,
      "state": "PENDING"
    },
    {
      "step_id": 2,
      "action": "PICKUP",
      "target_id": "kitchen",
      "priority": "HIGH",
      "item_name": "Heiße Suppe",
      "inferred_physics_tags": ["TIME_CRITICAL", "SPILL_SENSITIVE"],
      "service_description": "",
      "dwell_time_s": 0.0,
      "state": "PENDING"
    },
    {
      "step_id": 3,
      "action": "GOTO",
      "target_id": "table_3",
      "priority": "HIGH",
      "item_name": "",
      "inferred_physics_tags": [],
      "service_description": "",
      "dwell_time_s": 0.0,
      "state": "PENDING"
    },
    {
      "step_id": 4,
      "action": "DELIVER",
      "target_id": "table_3",
      "priority": "HIGH",
      "item_name": "Heiße Suppe",
      "inferred_physics_tags": [],
      "service_description": "",
      "dwell_time_s": 0.0,
      "state": "PENDING"
    },
    {
      "step_id": 5,
      "action": "GOTO",
      "target_id": "table_1",
      "priority": "LOW",
      "item_name": "",
      "inferred_physics_tags": [],
      "service_description": "",
      "dwell_time_s": 0.0,
      "state": "PENDING"
    },
    {
      "step_id": 6,
      "action": "SERVICE",
      "target_id": "table_1",
      "priority": "LOW",
      "item_name": "",
      "inferred_physics_tags": [],
      "service_description": "Tisch abwischen",
      "dwell_time_s": 2.0,
      "state": "PENDING"
    }
  ]
}
```

#### Beispiel: Abgelehnter Off-Topic-Auftrag (`"Was ist 10 mal 10?"`)
```json
{
  "status": "UNPLANNABLE",
  "error_code": "OFF_TOPIC",
  "steps": []
}
```

#### Enums in `MissionStep`
- `action`: `"GOTO"` | `"PICKUP"` | `"DELIVER"` | `"SERVICE"`
- `priority`: `"HIGH"` | `"NORMAL"` | `"LOW"`
- `state`: `"PENDING"` | `"IN_PROGRESS"` | `"COMPLETED"` | `"FAILED"` | `"CANCELLED"` (vom Backend verwaltet; fehlt im LLM-Output und startet mit `"PENDING"`)
- `target_id`: strikt aus `{"kitchen", "table_1", "table_2", "table_3", "table_4", "table_5", "table_6"}`

---

### 3.6 `ActionPlan` (Planungs-Agent-Output)

Minimaler Output des Planungs-Agenten (vom Backend um `step_id`, `attempt`, `target_id`, `status` ergänzt):

```json
{
  "step_id": 3,
  "attempt": 1,
  "target_id": "table_3",
  "waypoints": [
    { "x": 4.4, "y": 5.9 },
    { "x": 5.8, "y": 6.0 },
    { "x": 6.1, "y": 6.0 }
  ],
  "target_speed_mps": 0.4,
  "status": "APPROVED"
}
```

`status`-Enum: `"PROPOSED"` | `"APPROVED"` | `"REJECTED"` | `"EXECUTING"` | `"COMPLETED"` | `"ABORTED"`.

---

### 3.7 `GuardrailResult` (2-Stufen-Safety- & Physik-Guardrail)

```json
{
  "approved": false,
  "status": "REJECTED",
  "stage": "PRE_FLIGHT",
  "runtime_action": "CONTINUE",
  "effective_max_speed_mps": 0.4,
  "limiting_factor": "SPILL_SENSITIVE",
  "violations": [
    {
      "code": "SPEED_EXCEEDS_CARGO_LIMIT",
      "message": "Geplante Geschwindigkeit 1.40 m/s überschreitet Ladungslimit 0.40 m/s (SPILL_SENSITIVE überschreibt TIME_CRITICAL).",
      "offending_entity_id": "tray",
      "segment_index": -1,
      "measured_value": 1.4,
      "limit_value": 0.4
    },
    {
      "code": "PERSON_SAFETY_VIOLATION",
      "message": "Wegsegment 0->1 unterschreitet Personen-Sicherheitsradius bei 'person_1' (1.35 m < 2.00 m).",
      "offending_entity_id": "person_1",
      "segment_index": 0,
      "measured_value": 1.35,
      "limit_value": 2.0
    }
  ]
}
```

#### Enums in `GuardrailResult`
- `status`: `"APPROVED"` | `"REJECTED"`
- `stage`: `"PRE_FLIGHT"` | `"RUNTIME_SHIELD"`
- `runtime_action`: `"CONTINUE"` | `"THROTTLE_SPEED"` | `"EMERGENCY_STOP_REPLAN"`
- `violations[].code`:
  - `"WALL_COLLISION"`
  - `"TABLE_COLLISION"`
  - `"PERSON_SAFETY_VIOLATION"`
  - `"SPEED_EXCEEDS_CARGO_LIMIT"`
  - `"SPEED_EXCEEDS_PERSON_LIMIT"`
  - `"INVALID_PLAN_FORMAT"`
  - `"TARGET_NOT_REACHED"`

---

### 3.8 `LogEvent` (Farblich strukturiertes Live-Log)

```json
{
  "id": 17,
  "sim_time_s": 14.25,
  "timestamp": "14:22:10",
  "category": "GUARDRAIL_REJECTED",
  "severity": "ERROR",
  "title": "Pre-Flight Guardrail: ABGELEHNT (Versuch 1/3)",
  "message": "Geplante Geschwindigkeit 1.40 m/s überschreitet Limit 0.40 m/s (SPILL_SENSITIVE).",
  "details": {
    "attempt": 1,
    "effective_max_speed_mps": 0.4,
    "violation_codes": ["SPEED_EXCEEDS_CARGO_LIMIT"]
  }
}
```

#### Enums in `LogEvent`
- `category`:
  - `"USER_COMMAND"` (Sprach-/Textbefehl)
  - `"COMMAND_REJECTED"` (Scope-Guardrail-Ablehnung – hartcodierte UI-Meldung)
  - `"SUPERVISOR"` (Missionszerlegung, Priorisierung, Reihenfolge-Optimierung, Re-Priorisierung)
  - `"PLANNER"` (Wegpunkt- & Geschwindigkeitsvorschlag)
  - `"GUARDRAIL_APPROVED"` (Pre-Flight GRÜN)
  - `"GUARDRAIL_REJECTED"` (Pre-Flight ROT)
  - `"RUNTIME_SHIELD"` (20-Hz-Drosselung oder Sofort-Stopp + Re-Planning)
  - `"SENSOR_EVENT"` (Ladungssensor beim `PICKUP` oder Personenerkennung)
  - `"EXECUTION"` (Schritt-Fortschritt, `PICKUP`, `DELIVER`, `SERVICE`)
  - `"SYSTEM"` (Konfiguration, Reset, Demo-Start)
- `severity`: `"INFO"` | `"SUCCESS"` | `"WARNING"` | `"ERROR"`

---

## 4. Zustandslose Agenten-JSON-Verträge (LLM-Kontext)

Beide Agenten kommunizieren über standardisierte OpenAI-kompatible `POST /v1/chat/completions`-Aufrufe (JSON-Modus, zustandslos).

### 4.1 Supervisor-Agent
- **Eingabe-JSON (User-Message):**
  ```json
  {
    "trigger": "NEW_USER_COMMAND",
    "user_command": "Bring das Steak aus der Küche zu Tisch 4 und räum danach Tisch 2 ab.",
    "perception": { "...WorldPerception..." },
    "remaining_steps": [],
    "sensor_event": null
  }
  ```
  Bei einem `PICKUP`-Sensor-Event lautet `trigger`: `"CARGO_SENSOR_UPDATE"`, `remaining_steps` enthält die verbleibenden Schritte und `sensor_event` enthält das tatsächlich erfasste `CargoItem`.
- **Ausgabe-JSON:** strikt `MissionPlan` (`status`, `error_code`, `steps`).

### 4.2 Planungs-Agent
- **Eingabe-JSON (User-Message):**
  ```json
  {
    "active_step": { "...MissionStep (GOTO)..." },
    "perception": { "...WorldPerception..." },
    "attempt": 2,
    "previous_plan": { "...ActionPlan..." },
    "rejection_feedback": { "...GuardrailResult..." }
  }
  ```
- **Ausgabe-JSON:** strikt `{ "waypoints": [{"x": ..., "y": ...}], "target_speed_mps": ... }`.

---

## 5. REST-API-Endpunkte

Der lokale C++-HTTP-Server (`cpp-httplib`, Standard-Port `8080`) stellt das Frontend und folgende REST-Endpunkte bereit:

| Methode | Pfad | Zweck | Request-Body | Response-Body |
| :--- | :--- | :--- | :--- | :--- |
| `GET` | `/` | Liefert `frontend/index.html` aus | – | `text/html` |
| `GET` | `/api/health` | Statusprüfung des Backends | – | `{ "status": "ok", "sim_hz": 20, "llm_mode": "MOCK" }` |
| `GET` | `/api/state` | Vollständiger Simulations-Snapshot für 3D-Szene, HUD, Ladung, Gedächtnis & Guardrail | – | `SimulationSnapshot` (s. u.) |
| `POST` | `/api/command` | Übergibt deutschen Sprach-/Textauftrag an den Supervisor (asynchron) | `{ "text": "..." }` | `202`: `{ "accepted": true, "request_id": 1 }` / `400`: `{ "error": "..." }` |
| `POST` | `/api/mission/cancel` | Bricht laufende Mission sicher ab & stoppt Roboter | – | `{ "ok": true }` |
| `POST` | `/api/demo/run` | Startet das integrierte Mock-/Demo-Szenario (inkl. Guardrail-Reject & Korrektur) | – | `202`: `{ "started": true }` |
| `GET` | `/api/items` | Listet alle aktuell platzierten Welt-Items | – | `{ "items": [ CargoItem, ... ] }` |
| `POST` | `/api/items` | Platziert ein freies oder Preset-Item auf einem Tisch oder in der Küche | `{ "name": "Heiße Suppe", "location_id": "kitchen", "physics_tags": ["TIME_CRITICAL", "SPILL_SENSITIVE"] }` | `201`: `CargoItem` |
| `DELETE` | `/api/items/:id` | Entfernt ein platziertes Welt-Item | – | `{ "deleted": true, "id": "..." }` |
| `POST` | `/api/items/clear` | Entfernt alle platzierten Welt-Items | – | `{ "ok": true }` |
| `GET` | `/api/config/llm` | Liest aktuelle LLM-Konfiguration (`api_key` maskiert) | – | `LlmConfig` (Public-Ansicht inkl. `has_api_key`) |
| `POST` | `/api/config/llm` | Aktualisiert LLM-Provider (`MOCK`, `OLLAMA`, `OPENAI_COMPATIBLE`) | `{ "mode": "OLLAMA", "base_url": "http://localhost:11434/v1", "model": "qwen2.5:3b", "api_key": "" }` | `LlmConfig` (Public-Ansicht) |
| `GET` | `/api/logs` | Liefert neue Live-Log-Einträge (`?since_id=0&limit=100`) | – | `{ "events": [ LogEvent, ... ], "last_id": 42 }` |
| `POST` | `/api/sim/reset` | Setzt Roboter, Personen, Mission und optional Gedächtnis/Items zurück | `{ "clear_items": false, "clear_memory": true }` | `{ "ok": true }` |
| `POST` | `/api/sim/pause` | Pausiert oder setzt die 20-Hz-Simulation fort | `{ "paused": true }` | `{ "paused": true }` |

### Struktur von `GET /api/state` (`SimulationSnapshot`)

```json
{
  "sim_time_s": 14.25,
  "sim_paused": false,
  "perception": { "...WorldPerception (nicht-allwissend)..." },
  "all_persons": [ "...alle Personen für die 3D-Ansicht inkl. visible_to_robot..." ],
  "world_items": [ "...alle auf Tischen/Küche liegenden Items..." ],
  "active_mission": { "...MissionPlan oder null..." },
  "current_step_index": 2,
  "active_plan": { "...freigegebener ActionPlan (grüne Route) oder null..." },
  "last_rejected_plan": { "...zuletzt abgelehnter ActionPlan (rote Route) oder null..." },
  "last_rejected_at_sim_time": 13.8,
  "last_guardrail": { "...letztes GuardrailResult oder null..." },
  "last_rejection_banner": "",
  "llm_config": {
    "mode": "MOCK",
    "base_url": "http://localhost:11434/v1",
    "model": "qwen2.5:3b",
    "has_api_key": false,
    "timeout_ms": 30000,
    "temperature": 0.1,
    "max_planning_retries": 3
  }
}
```
