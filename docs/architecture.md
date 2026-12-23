# Architecture de `hestiad`

Démon Rust mono-processus déployé sur un **LXC Proxmox dédié** sous **systemd**,
pilotant une chaudière Viessmann Vitocrossal 300 CU3A dont le codage physique est
**verrouillé à C5:48** (voir [domain-rules.md](domain-rules.md) §0).
Trois canaux, trois responsabilités strictement séparées :

| Canal | Rôle | Jamais utilisé pour |
| --- | --- | --- |
| **WebSocket HA** (`/api/websocket`) | Lectures d'état, **commandes**, **heartbeat 60 s** | Publication de capteurs |
| **REST HA** | Fallback **borné** (resync, secours si WS coupée) | Retry sur timeout applicatif ViCare |
| **MQTT (Mosquitto)** | Publication Discovery des capteurs calculés + commandes UI `hestia/cmd/#` | Heartbeat de sécurité, écritures ViCare directes |

## Vue d'ensemble

```mermaid
flowchart LR
    subgraph Materiel["Matériel & Cloud (via HA)"]
        ViCare["ViCare Cloud"]
        ZHA["Zigbee / ZHA (thermostat1, thermo_1/2)"]
        Gazpar["Gazpar GRDF"]
        UI["Helpers UI & plannings"]
        Sun["sun.sun + weather.* (optionnel)"]
    end

    subgraph Hestia["Démon Rust : hestiad"]
        WS["Client HA WS + REST fallback\n(resync + backoff)"]
        Core["Moteur pur de régulation\nheating / trv / curve / ecs / aeration / gas / telemetry\n+ thermal (modèle 4×4 auto-appris, Lots 1-3)"]
        DB[("SQLite WAL\nacteur dédié")]
        Pub["StatePublisher\nMQTT Discovery + LWT"]
    end

    subgraph HA["Home Assistant"]
        WD["Watchdog minimal\n(heartbeat WS > 5 min)"]
        Dash["Dashboards / Alexa / InfluxDB"]
        Notif["Notifications multi-canal"]
    end

    ViCare & ZHA & Gazpar & UI & Sun --> WS
    WS --> Core
    Core <--> DB
    Core -->|"call_service (in-flight + cooldown + quota)"| WS
    Core -->|"heartbeat 60 s (WS)"| WD
    Core --> Notif
    Core --> Pub
    Pub --> Dash
    WD -.->|"si silence WS > 5 min"| ViCare
```

## Runtime et moteur pur

- **Boucle tokio** (`runtime.rs`) : événements WS, tick 60 s, timers locaux
  `Europe/Paris` recalculés à chaque échéance (`00:00`, `03:30`, `06:00`,
  `19:00`, `20:30`, `22:00`) — **jamais** `+ 86 400 s` (gestion DST par
  `chrono-tz`).
- **Moteur pur** (`domain/engine.rs`) :
  `evaluate(snapshot, state, now_ms, cfg, events) -> EngineOutput`
  (nouvel état + commandes + alertes + capteurs + shadow_diffs). Aucune
  entrée/sortie réseau ou disque pendant l'évaluation → tests 100 %
  déterministes avec `FakeClock`.
- **Modèle thermique** (`domain/thermal.rs`, Lots 1-3) : apprenant 4×4
  WLS en ligne par pièce (22 candidats `τ`/`τ_off`, oubli 14 j **par fenêtre
  valide uniquement**), modèle solaire (`sun.sun` + `weather.*` optionnelle +
  NOAA), simulations `predict_minutes` / `extreme_ahead`, `PreheatTracker`
  salon/chambre séparés, et helper pur unifié `inertia_decision` (Lot 3).
  Appelé **après** `heating`, `trv`, `curve`, `ecs`,
  `gas` ; n'émet **aucune commande**. Lot 1 : shadow pur (aucune décision
  de régulation modifiée). Lots 2-3 : `thermal::build_context` pré-calcule
  le contexte avant `heating::evaluate_with_thermal`, qui consomme les
  modèles pour le préchauffage adaptatif / l'arrêt anticipé
  (`schedule`+`full`) et la régulation par inertie (`full` uniquement) ;
  la décision d'inertie est calculée une seule fois dans `heating` et
  republiée à l'identique par `thermal::evaluate`.
  Prévisions `weather.get_forecasts` rafraîchies toutes
  30 min hors boucle domaine (tâche tokio dédiée, cache injecté dans
  `WorldSnapshot.hourly_forecast`, expiration 90 min).
- **Lectures strictes** : `SensorReading<T>` =
  `Valid(T) | Unavailable | Unknown | NullAttribute | ParseError`. Toute
  donnée HA manquante, `null` ou non numeric est **explicite** ; le code
  domaine doit prendre une décision de sûreté dédiée. Jamais de coercion à
  `0` ni à une température de confort.
- **Entité ignorée** : `binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump`
  n'a **aucun champ** dans `WorldSnapshot` (relais non câblé sur une boucle
  ECS physique) — jamais lue, jamais journalisée thermiquement.

## Machines à états (types verrouillés, `domain/types.rs`)

- **`VicareMode`** : `forcedNormal`, `dhw`, `dhwAndHeating`, `forcedReduced`,
  `standby`.
- **`AbsenceTier`** : `present`, `short_outing` (< 2 h), `medium_away`
  (2–4 h), `long_away` (≥ 4 h), `forced_away`, `preheating_return`.
- **`EcsState`** : `off` (10 °C), `evening_charge`, `anti_legionella_active`,
  `boost_active`, `late_return_recharge`, `morning_catchup`.
- **`ValveLockState`** (verrou radiateur chambre) : `normal`, `suspecting`,
  `auto_recovering`, `locked`. **`AutoRecovering` est non bloquant** : la
  séquence **5 °C → 20 s → 25 °C** est pilotée par un timestamp `resume_at_ms`
  réévalué aux événements suivants — **aucun `sleep`** dans la boucle WS.
- **`ControlDomain`** (écriture granulaire) : `gas_factor`, `curve`, `ecs`,
  `aeration`, `heating`, `trv`, `mirror` — ou aucun (`none`).

Les règles métier chiffrées de chaque machine sont spécifiées dans
[domain-rules.md](domain-rules.md).

## Persistance SQLite (`store/`)

- **Acteur dédié** (`store/actor.rs`) : un `std::thread` isolé possède la
  connexion `rusqlite` et communique par `mpsc`/`oneshot`. **Jamais de
  `rusqlite` bloquant sur les workers tokio** — un checkpoint WAL ou un
  `VACUUM INTO` ne peut pas faire expirer le ping/pong WS.
- **Conventions strictes** (`migrations/0001_init.sql`) :
  - tous les timestamps UTC en **`INTEGER` epoch millisecondes** (`i64`) —
    tri numérique exact, zéro bug ASCII sur les sous-secondes ;
  - seule la date locale **`paris_date` en `TEXT 'YYYY-MM-DD'`**
    (`Europe/Paris`) ;
  - booléens en `INTEGER 0/1` avec `CHECK` ;
  - pragmas à chaque ouverture : `journal_mode=WAL`, `foreign_keys=ON`,
    `busy_timeout=5000`.
- **Tables** : `schema_meta`, `kv_state` (état singleton JSON), `safety_locks`
  (verrous persistants, dont `accumulated_hot_ms` en temps **effectif**),
  `binary_intervals` (intervalles brûleur/ECS, un seul intervalle ouvert par
  kind garanti par index unique partiel), `daily_energy` (indexée par
  `paris_date`), `temp_samples`, `action_log` (audit + quota ViCare),
  `shadow_diff_log` (parité Phase 1).
- **Hydratation `temp_samples` au boot** (Lot 1) : le cache en mémoire
  `EngineState.temp_samples` est `#[serde(skip)]` (sorti de `kv_state`) et
  rechargé depuis SQLite **avant la boucle d'évaluation** via
  `temp_samples_since_with_anchor` (index couvrant `PRIMARY KEY (sensor_key,
  ts_ms)`) : outside 26 h, chambre/salon 2 h, **+ 1 ancre `≤ cutoff`**.
  Rétention alignée dans `aeration::prune_samples` ; aucun
  `dirty_temp_samples` parasite au premier tick. L'état thermique
  (`EngineState.thermal`) est récursif/en ligne (sommes d'équations
  normales, pas de buffer de fenêtres) et persiste dans `kv_state`.
- **CLI hors-ligne** : `hestiad report-thermal` lit `kv_state` en lecture
  seule (modèles + trackers) ; `--replay` rejoue `temp_samples` +
  `binary_intervals` avec un proxy brûleur fusionné (≤ 8 min, hors ECS) —
  approximation hors-ligne labelisée, sans effet sur la base.
- **Purge quotidienne à 03:30 Europe/Paris** : `temp_samples` 7 j,
  `binary_intervals` 90 j, `action_log` 90 j, `shadow_diff_log` 30 j,
  `daily_energy` illimité.
- **Sauvegarde** : `VACUUM INTO` via l'acteur (cohérente à chaud, aucun
  fichier `-wal`/`-shm` ne change de propriétaire), puis vérification **sur la
  copie de destination** par `spawn_blocking` avec SQLite `read-only` +
  `immutable=1` : `PRAGMA integrity_check`, version de schéma et tables Hestia
  requises, sans migration ni création de sidecars — voir
  [operations.md](operations.md).
- **Intégrité des états** : les timestamps de cooldown observés sont
  monotones ; les floats non finis sont refusés avec le nom du champ avant
  sérialisation JSON et après rechargement, jamais convertis silencieusement
  en `null`.

## Résilience

- **WebSocket HA** : auth par token, `ping`/`pong` 30 s, timeout lecture 75 s,
  timeout `call_service` 15 s. Sur perte réseau ou reboot HA : reconnexion
  **exponentielle avec jitter** (1 s → 2 s → … → 60 s) puis **resync complet
  `get_states`** avant toute décision — aucune commande sur un snapshot
  partiel.
- **Fallback REST strictement borné** : autorisé **uniquement si la connexion
  WS est fermée/coupée**. Jamais de fallback ni de retry sur un timeout
  applicatif `call_service` ViCare (un timeout signifie un cloud Viessmann
  lent, pas un abandon côté HA).
- **Verrou `in_flight_writes`** : cache mémoire `HashMap<EntityId,
  (valeur, Instant)>` de TTL **105 s** (borné 90–120 s,
  `HESTIA_IN_FLIGHT_TTL_S`) qui bloque toute réémission identique tant que le
  poll cloud ViCare (~60 s) n'a pas convergé (`outcome = in_flight_skipped`).
- **Quota ViCare** : comptage exact des `vicare_cost` par `paris_date` dans
  `action_log` ; alerte interne à 100 écritures/j ; disjoncteur
  `HESTIA_MAX_VICARE_WRITES_PER_DAY=200` (bypassé uniquement pour l'hors-gel
  < 8 °C) ; tout `skipped_quota` émet une notification `critical`.
- **Mode dégradé** : `hestiad` observe `input_boolean.hestia_degraded_mode`.
  À `on` explicite (`Valid(true)`), **toute écriture est suspendue
  immédiatement** (`outcome = suspended_watchdog`) jusqu'à reprise propre
  (heartbeat frais + resync + acquittement). `unknown`/`unavailable` ne sont
  pas convertis en `on` et ne suspendent pas à eux seuls ; le repli thermique
  et la récupération à deux heartbeats restent portés par le package HA.
- **Heartbeat** : `input_datetime.hestia_heartbeat` écrit toutes les **60 s
  via WS** — le **même canal que les commandes** — pour que le watchdog HA ne
  dépende pas de Mosquitto (anti-split-brain). Un `sensor.hestia_heartbeat`
  MQTT est publié **pour l'UI uniquement**.
- **MQTT** : LWT `hestia/availability` (`offline`) ; republication complète
  **ordonnée** au démarrage et sur chaque `ConnAck` ; rejet des commandes
  `retained` ; `DISCONNECT` gracieux **sans** publier `offline`. Détail dans
  [ha-contract.md](ha-contract.md).
- **Arrêt gracieux** : `SIGTERM`/`SIGINT` → arrêt de la boucle, `DISCONNECT`
  MQTT propre, flush de l'acteur SQLite.

## Notifications (`notify/`)

Multi-canal natif : HA `notify.mobile_app_*`, webhook Discord, bot Telegram
(optionnels via env). **Routage par sévérité** : `critical` → tous les canaux
configurés ; `warning` → HA mobile + Discord + Telegram ; `info` → Discord +
log. En mode **shadow** (`HESTIA_CONTROL_DOMAINS=none`), iPhone/Telegram sont
**muets** ; seul le log structuré est systématique et Discord ne reçoit
`[SHADOW]` que si `HESTIA_SHADOW_DISCORD=true`. Anti-spam dédié (court-cycle
2 h, rappels 10h00).

## Logs structurés

`tracing` + `tracing-subscriber` (JSON sur stdout → journald). Champs
obligatoires : `ts`, `level`, `module`, `active_domains`, `tick_id`,
`decision`, `reason`, `vicare_writes_today`, `latency_ms`. **Masquage garanti**
de `HA_TOKEN`, `MQTT_PASS`, `DISCORD_WEBHOOK_URL`, `TELEGRAM_BOT_TOKEN` par
implémentation `Debug` personnalisée dans `config.rs`. Filtre via `RUST_LOG`.
