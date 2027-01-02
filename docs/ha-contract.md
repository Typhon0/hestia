# Contrat HA ↔ `hestiad`

Contrat d'interface exhaustif. Les `entity_id` listés sont **canoniques** :
les conserver garantit la compatibilité des dashboards, d'Alexa, de l'export
InfluxDB (`192.168.1.171:8086`, bucket `heating`) et de `hermes-scripts/`.
Les slugs, `device_class`, `state_class` et `unit_of_measurement` sont ceux du
catalogue `src/runtime.rs` ; leur confrontation à un relevé réel
`GET /api/states` reste une validation opérateur au déploiement, jamais un
appel effectué par les tests locaux.

## 1. Canal d'entrée et de commande

- **WebSocket HA** (`/api/websocket`) — canal principal : auth token,
  `subscribe_events state_changed` et `hestia_command`, `get_states`,
  `call_service` ;
  ping/pong 30 s, timeout lecture 75 s, timeout `call_service` 15 s ;
  reconnexion exponentielle avec jitter puis **resync complet** avant toute
  décision.
- **REST HA** — fallback **strictement borné** : `GET /api/states` (resync,
  diagnostic) et `POST /api/services/...` **uniquement si le WS est
  fermé/coupé**. Jamais de fallback REST ni de retry sur un timeout
  applicatif `call_service` ViCare.

## 2. Entités lues par `hestiad`

| Catégorie | Entités |
| --- | --- |
| **ViCare** | `climate.vitrocrossal_300_cu3a_heating` (state, attrs `active_vicare_mode`, `temperature` **nullable**), `number.vitrocrossal_300_cu3a_dhw_temperature`, `number.vitrocrossal_300_cu3a_normal_temperature`, `number.vitrocrossal_300_cu3a_heating_curve_shift`, `number.vitrocrossal_300_cu3a_heating_curve_slope`, `sensor.vitrocrossal_300_cu3a_outside_temperature`, `sensor.vitrocrossal_300_cu3a_supply_temperature`, `sensor.vitrocrossal_300_cu3a_boiler_temperature`, `sensor.vitrocrossal_300_cu3a_burner_modulation`, `sensor.vitrocrossal_300_cu3a_dhw_storage_temperature`, `binary_sensor.vitrocrossal_300_cu3a_burner`, `binary_sensor.vitrocrossal_300_cu3a_dhw_charging`, `binary_sensor.vitrocrossal_300_cu3a_circulation_pump`, `binary_sensor.vitrocrossal_300_cu3a_frost_protection` |
| **Pièces / TRV** | `sensor.thermo_1_temperature` et `sensor.thermo_1_battery` (chambre), `sensor.thermo_2_temperature` et `sensor.thermo_2_battery` (salon), `climate.thermostat1` (state, attrs `temperature`, `current_temperature`), `sensor.thermostat1_voltage`, `sensor.thermostat1_battery`, `binary_sensor.thermostat1_calibrated`, `binary_sensor.thermostat1_valve_alarm`, `select.thermostat1_sensor`, `number.thermostat1_external_temperature_input`, `switch.thermostat1_window_detection` |
| **Présence / plannings** | `zone.home`, `schedule.schedule_chauffage_salon`, `schedule.schedule_chauffage_chambre`, `input_datetime.chauffage_retour_prevu`, `input_datetime.house_empty_since` |
| **Gazpar** | `sensor.gazpar_card` (attr `daily`), `sensor.gazpar_temperature`, `sensor.gaz_kwh_jour`, `sensor.gaz_kwh_mois`, `sensor.gaz_kwh_annee` |
| **Helpers UI** | `input_number.heating_chambre_sleep/eco/away`, `input_number.heating_salon_day/evening/night/away/away_short`, `input_number.gaz_price_kwh`, `input_number.dju_base_temperature`, `input_number.gaz_converter_factor_kwh_m3`, `input_boolean.chauffage_mode_absence_forcee` (écrit uniquement à l'auto-effacement au retour `zone.home` 0 → >0, §3), `input_boolean.ecs_coupure_weekend_absent`, `input_boolean.heating_curve_autotuning_enabled`, `input_boolean.ecs_rattrapage_legionelle`, `input_boolean.ecs_rattrapage_matinal_requis`, `input_datetime.thermostat1_last_set`, `input_datetime.heating_curve_last_shift_change`, `input_datetime.heating_curve_last_slope_change` |
| **Watchdog / miroirs** | `input_boolean.hestia_degraded_mode`, `input_boolean.hestia_watchdog_active`, `input_boolean.securite_vanne_chambre_bloquee` (repli legacy : `input_boolean.security_valve_locked`), `input_datetime.vicare_last_mode_change` |
| **Solaire & météo (Lot 1)** | `sun.sun` (attr `elevation`), entité `weather.*` configurée par `HESTIA_WEATHER_ENTITY` (state → condition, attr `cloud_coverage` ; pourcentages normalisés à l'usage). Le domaine `weather.*` est accepté en entrée WS (lecture seule, jamais auto-publié) mais seul l'entity_id configuré est décodé |
| **Humidité pièces (DIN 4108-2, optionnel)** | Entités configurées par `HESTIA_CHAMBRE_HUMIDITY_ENTITY` (défaut `sensor.thermo_1_humidity`) et `HESTIA_SALON_HUMIDITY_ENTITY` (défaut `sensor.thermo_2_humidity`) ; variable **absente = activée** avec le défaut, **vide `""` = pièce désactivée**. Les entity_ids configurés passent le filtre WS `state_changed` et le resync **dynamiquement** (jamais hardcodés dans la whitelist) ; une entité absente de HA reste `Unknown` sans erreur |
| **Read-backs techniques** | `sensor.vitrocrossal_bruleur_temps_ecs_jour` (secours si le registre interne est absent), `binary_sensor.chute_temperature_chambre` attr `sample_count` (témoin de reboot HA conservé dans le snapshot mais ignoré par le moteur), `sensor.consigne_chauffage_salon` et `sensor.consigne_chauffage_chambre` (comparaisons shadow uniquement) |

**Sources ou cibles HA uniquement, non lues par le décodeur** :
`sensor.gazpar_energy` et `sensor.gazpar_volume` alimentent les
`utility_meter` ; `input_boolean.hestia_takeover_active` reste une bascule HA ;
`input_datetime.hestia_heartbeat` est écrit sans être relu ;
`water_heater.vitrocrossal_300_cu3a_domestic_hot_water` n'est une cible qu'en
mode `entity`. `sensor.vitrocrossal_allumages_derniere_heure` n'est **pas**
relu : le compteur interne `telemetry.starts_last_hour` fait autorité.

> ⛔ **`binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump` est
> explicitement blacklistée** dans le désérialiseur : jamais lue, jamais
> utilisée (relais non câblé sur une boucle ECS physique).

Toute valeur lue transite par `SensorReading<T>` : `null`,
`unavailable`, `unknown` ou parse invalide ne sont **jamais** convertis en
zéro ou en valeur par défaut silencieuse.

## 3. Services appelés par `hestiad`

| Service HA | Cible | Garde-fous | Coût quota ViCare |
| --- | --- | --- | --- |
| `vicare.set_vicare_mode` | `climate.vitrocrossal_300_cu3a_heating` | chauffe min 15 min ; repos 45 min jour / 25 min nuit ; 10/30 min absence ; bypass hors-gel < 8 °C ou absence forcée → `dhw` (grâce 120 s) ; cache `in_flight_writes` TTL 105 s | 1 |
| **1 service unique** : `number.set_value` si `HESTIA_VICARE_TARGET_SERVICE=number` (défaut), sinon `climate.set_temperature` si `entity` | `number.vitrocrossal_300_cu3a_normal_temperature` ou `climate.vitrocrossal_300_cu3a_heating` | uniquement si `current_temp` valide, arrondi différent, et absent d'`in_flight_writes` ; jamais les deux services | 1 (jamais 2) |
| `number.set_value` | `number.vitrocrossal_300_cu3a_heating_curve_shift` | anti-rebond **2 h**, bloqué pendant `dhw_charging`, `in_flight_writes` | 1 |
| `number.set_value` | `number.vitrocrossal_300_cu3a_heating_curve_slope` | 20h30, `T_ext ≤ -1,0 °C`, anti-rebond **20 h**, plage [1,1 ; 1,3], `in_flight_writes` | 1 |
| **1 service unique**, piloté par le même réglage : `number.set_value` si `number` (défaut), sinon `water_heater.set_temperature` si `entity` | `number.vitrocrossal_300_cu3a_dhw_temperature` ou `water_heater.vitrocrossal_300_cu3a_domestic_hot_water` | transitions ECS (19h, 20h30, 22h, `first_charge_done`, 06h, boost, retour, absence) + `in_flight_writes` ; jamais les deux cibles | 1 (jamais 2) |
| `climate.set_temperature` / `climate.set_hvac_mode` / `switch.turn_off` / `number.set_value` | `climate.thermostat1` et entités Zigbee | **local Zigbee** ; anti-battement **20 min** (hors urgence), `abs(Δ) > 0,2 °C`, auto-rattrapage max 1×/h ; sync sonde externe hystérésis **±0,7 °C** / cooldown **15 min** | 0 |
| `select.select_option` | `select.thermostat1_sensor` (options `internal` / `external` — **les chaînes d'options exactes doivent être validées contre l'entité HA réelle**) | uniquement si `HESTIA_TRV_FORCE_EXTERNAL=true` (défaut `false`) ; amorçage puis bascule, repli après **30 min** d'invalidité thermo_1, retour après **10 min** de validité continue, **≥ 30 min** entre deux écritures ; select observé `unknown` → jamais d'écriture aveugle ; domaine `trv`, muet en shadow, `in_flight_writes` | 0 |
| `input_number.set_value` | `input_number.gaz_converter_factor_kwh_m3` | seulement si facteur GRDF `> 9,0` et différent (domaine `gas_factor`) | 0 |
| `input_datetime.set_datetime` | `input_datetime.hestia_heartbeat` | **toutes les 60 s via WS** (même canal que les commandes → anti-split-brain) | 0 |
| `input_boolean.turn_on` / `input_boolean.turn_off` | `input_boolean.ecs_rattrapage_legionelle`, `input_boolean.ecs_rattrapage_matinal_requis` | flags de rattrapage ECS persistés et relus pour resynchronisation (domaine `ecs`) | 0 |
| `input_boolean.turn_off` | `input_boolean.chauffage_mode_absence_forcee` | **auto-effacement de l'absence forcée au retour** (incident 01/01/2027) : uniquement sur la transition observée `zone.home` **0 → >0** (`last_zone_home == Some(0)` avant mise à jour + compte courant `> 0`) et helper encore `Valid(true)` ; jamais si le helper a été activé manuellement maison présente (`previous_home` `None` ou `Some(> 0)`, boot à froid inclus), ni si la lecture du helper ou du compte est invalide (domaine `heating`, une seule écriture par retour) | 0 |
| `input_datetime.set_datetime` / `input_boolean.turn_*` | `input_datetime.vicare_last_mode_change`, `input_boolean.securite_vanne_chambre_bloquee` | **miroirs de rollback** (domaine `mirror`) : cooldown ViCare monotone plus récent que le helper, puis absence de renvoi après convergence ; vrai verrou TRV ; zéro écriture en shadow | 0 |
| `timer.start` / `timer.cancel` | `timer.hot_water_boost` | **miroir visuel Lovelace uniquement** — jamais écouté comme déclencheur | 0 |
| `notify.*` (multi-canal) | `HESTIA_NOTIFY_SERVICES`, Discord, Telegram | routage par sévérité ; muets iPhone/Telegram en shadow ; anti-spam | 0 |
| `weather.get_forecasts` (`return_response: true`) | entité `HESTIA_WEATHER_ENTITY` | **lecture seule** ; au démarrage puis toutes les **30 min** via WS ; **strictement sans retry ni fallback REST** ; enveloppe `result.response[entity_id].forecast`, 24 points max ; erreur → `warn` + expiration du cache (90 min), jamais de blocage de la boucle | 0 |

**Règle T1 prioritaire** : si `climate.*_heating.attributes.temperature` est
`null`, `unavailable`, `unknown` ou invalide, la décision de chauffage ne
produit **aucune commande** : ni écriture ViCare, ni miroir Phase 3 de
`vicare_last_mode_change`, même lorsqu'un cooldown confirmé plus récent existe.
Le domaine `mirror` ne contourne jamais cette garde zéro-écriture.

**TRV mode externe (Lot 1)** : deux variables d'environnement
supplémentaires — `HESTIA_TRV_FORCE_EXTERNAL` (booléen, défaut `false` :
autorise le gestionnaire de sonde à écrire `select.thermostat1_sensor`) et
`HESTIA_TRV_EXTERNAL_REFRESH_MIN` (entier ≥ 0, défaut `30`, `0` = désactivé :
rafraîchissement périodique de `number.thermostat1_external_temperature_input`,
cooldown 15 min toujours appliqué). Nouvelle alerte
**`trv_sensor_fallback_internal`** (`Warning`, domaine `trv`, anti-spam 24 h)
lors du repli sur la sonde interne après 30 min de perte de `thermo_1`.
Protocole de test manuel obligatoire avant activation : voir
[operations.md](operations.md) et le caution de
[domain-rules.md](domain-rules.md) §2 (risque sur la détection de vanne
bloquée).

**Exercice hebdomadaire de vanne (Lot 4)** : variable d'environnement
`HESTIA_TRV_EXERCISE_ENABLED` (booléen, défaut `false`). Une fois activé,
une séquence non bloquante `5 °C → 20 s → 25 °C → 60 s → cible normale`
est déclenchée le **dimanche entre 12 h et 20 h Europe/Paris**, au plus
**une fois par 7 jours**, via les mêmes services Zigbee locaux que la
régulation TRV (`climate.set_temperature` sur `climate.thermostat1`,
domaine `trv`, **coût quota ViCare 0**, muet en shadow). Déclencheur et
interruptions détaillés dans [domain-rules.md](domain-rules.md) §2 ;
pendant l'exercice la fenêtre d'apprentissage thermique chambre est
marquée `disturbed` (§8).

`input_boolean.chauffage_mode_absence_forcee` est lu en permanence et **écrit
par `hestiad` dans un seul cas** : l'auto-effacement au retour à la maison —
sur la transition observée `zone.home` **0 → >0**, si le helper est encore
`on`, le domaine `heating` émet `input_boolean.turn_off` (incident 01/01/2027 :
maison restée bloquée en absence forcée 2 h 21 min jusqu'à un reset manuel) ;
la maison sort de l'absence forcée au tick suivant, une fois le helper relu
`off`. Jamais d'écriture si le helper a été activé **manuellement maison
présente** (`zone.home` précédent `None` ou `> 0` — boot à froid inclus) ni si
la lecture du helper ou du compte de présence est invalide. En dehors de ce
cas, sa remise à zéro reste côté HA. `input_boolean.hestia_takeover_active`
est également une bascule HA hors périmètre du décodeur.

**Exclusion watchdog** : si `input_boolean.hestia_degraded_mode == on`,
toute écriture est suspendue immédiatement (`outcome = suspended_watchdog`).
Seul l'état explicitement `on` (`Valid(true)`) déclenche cette suspension :
`unknown`/`unavailable` ne sont pas silencieusement convertis en `on` et ne
suspendent pas à eux seuls ; le package HA ci-dessous porte le repli thermique
et la récupération à deux heartbeats.

**Quota** : comptage exact par `paris_date` dans `action_log` ; alerte
interne à 100 écritures/j ; disjoncteur `HESTIA_MAX_VICARE_WRITES_PER_DAY=200`
(bypass hors-gel < 8 °C uniquement) ; tout `skipped_quota` → notification
`critical` (anti-spam 1×/h).

## 4. Publication MQTT Discovery (canal de sortie)

Publication via le **broker Mosquitto existant** (`rumqttc`), derrière le
trait `StatePublisher` (`MqttDiscoveryPublisher` en production,
`FakePublisher` en tests).

### 4.1 Format des messages (verrouillé)

- **Discovery** : `homeassistant/<domain>/<object_id>/config`, payload
  **`retained`**, contenant :
  - **`unique_id` stable** : pour les 74 entités, reprise à l'identique de
    l'ID **legacy explicite** catalogué dans `canonical_definitions()`
    (`src/runtime.rs`). Ces exceptions sont normatives : ne jamais les renommer
    en `hestia_<object_id>`, sous peine d'orpheliner le registre et l'historique.
    `hestia_<object_id>` n'est que le fallback du publisher si l'ID est vide ;
  - **`default_entity_id` au format complet** `"<domain>.<object_id>"`
    (ex. `"sensor.gaz_kwh_jour_effectif"`, HA ≥ 2025.10) ;
  - `device` commun **« Hestia Daemon »** (`identifiers: ["hestia_daemon"]`)
    ;
  - `state_topic: hestia/state/<object_id>` (**retained**) ;
  - **`json_attributes_topic: hestia/attributes/<object_id>`** pour les
    entités à attributs riches — notamment
    `sensor.vitrocrossal_conseil_loi_d_eau` avec **`recommandation_action`
    et `zone_climatique`** (lus par le dashboard) ;
  - `availability_topic: hestia/availability` partagé ;
  - pour les `binary_sensor`, **`payload_on: "on"`** et
    **`payload_off: "off"`** explicites ; les états publiés sont normalisés en
    minuscules `on`/`off`. Tout autre payload serait rejeté par HA
    (« No matching payload found », état périmé conservé) : l'état
    **inconnu** d'un `binary_sensor` est donc publié avec le payload
    littéral **`None`** (sentinelle `PAYLOAD_NONE` de HA → état `unknown`),
    jamais avec le littéral `unknown`.
- **LWT** : à la connexion, `hestia/availability` est enregistré avec le
  payload **`offline`** (Last Will & Testament) → tous les capteurs passent
  `unavailable` instantanément si le démon meurt brutalement.
- **Commandes UI → hestiad** : topics `hestia/cmd/#` (ex.
  `hestia/cmd/ecs_boost_1h`, `hestia/cmd/ecs_boost_cancel`,
  `hestia/cmd/rearm_trv_lock`). **Tout message `retain == true` sur
  `hestia/cmd/#` est rejeté** (empêche le rejeu d'un ancien boost ou
  réarmement à chaque reconnexion du broker).

### 4.2 Republication ordonnée (démarrage et chaque `ConnAck`)

Dès que `hestiad` se connecte ou se reconnecte au broker — y compris après
bascule vers un nouveau broker — il republie **dans l'ordre** :

1. `hestia/availability` = **`online`** ;
2. tous les payloads **Discovery** (`retained`, `unique_id` strictement
   identiques) ;
3. le **dernier état** de chaque capteur (`retained`) + attributs.

Comme les `unique_id` ne changent jamais, HA rattache automatiquement les
entités existantes : **aucun doublon `*_2`**, historique LTS/InfluxDB
préservé. C'est ce mécanisme qui rend une **migration Mosquitto zéro impact**
(voir [operations.md](operations.md)).

### 4.3 Arrêt gracieux

Sur `SIGTERM`/`SIGINT` : envoi d'un paquet MQTT **`DISCONNECT` propre sans
publier `offline`** sur `hestia/availability` — le LWT ne s'active pas, donc
**zéro coupure `unavailable` fantôme** sur les capteurs lors des mises à
jour du binaire.

### 4.4 Mode shadow (Phase 1)

Si **`HESTIA_PUBLISH_SHADOW_PREFIX=true`** (booléen, défaut `false`), le
préfixe **fixe** `hestia_shadow_` est appliqué : `sensor.hestia_shadow_*` et
`homeassistant/sensor/hestia_shadow_*/config`, avec des `unique_id` shadow
stables et distincts. Le préfixe n'est pas une chaîne configurable. Les
divergences sont journalisées dans `shadow_diff_log`.

## 5. Entités publiées par `hestiad`

- **Régulation / statuts** : `sensor.chauffage_statut`,
  `sensor.statut_chauffage_global`, `sensor.regime_loi_d_eau`
  (libellé « Plancher C5:48 (Shift +4) » — codage physique verrouillé C5:48),
  `sensor.consigne_chauffage_salon`, `sensor.consigne_chauffage_chambre`,
  `sensor.chauffage_sante_globale`, `binary_sensor.vanne_chambre_anomalie_debit`,
  `binary_sensor.securite_vanne_chambre_bloquee`.
- **Télémétrie chaudière** : `sensor.vitrocrossal_allumages_derniere_heure`,
  `sensor.vitrocrossal_allumages_jour`, `sensor.vitrocrossal_allumages_hier`,
  `sensor.vitrocrossal_bruleur_temps_ecs_jour`,
  `sensor.vitrocrossal_bruleur_temps_total_jour`,
  `sensor.vitrocrossal_bruleur_temps_total_hier`,
  `sensor.vitrocrossal_bruleur_temps_ecs_hier`,
  `sensor.vitrocrossal_heures_bruleur_jour`,
  `sensor.vitrocrossal_heures_bruleur_hier`,
  `sensor.vitrocrossal_duree_moyenne_cycle`, `sensor.vitrocrossal_statut_cycle`,
  `sensor.vitrocrossal_efficacite_condensation`,
  `sensor.vitrocrossal_depart_recommande_loi_d_eau`,
  `sensor.vitrocrossal_conseil_loi_d_eau` (attrs `recommandation_action`,
  `zone_climatique`), `sensor.vitrocrossal_puissance_bruleur_live`.
- **Gaz & énergie** : `sensor.gaz_kwh_jour_effectif`,
  `sensor.gaz_m3_jour_effectif`, `sensor.gaz_cout_jour`, `sensor.gaz_kwh_hier`,
  `sensor.gaz_kwh_avant_hier`, `sensor.gaz_kwh_j_3`, `sensor.gaz_cout_hier`,
  `sensor.gaz_officiel_*` (dernier jour + recalage + écart télémétrie),
  `sensor.gaz_cout_mois`, `sensor.gaz_cout_annee`, `sensor.gaz_projection_mois`,
  `sensor.gaz_projection_cout_mois`, `sensor.gaz_reference_jour_kwh`,
  `sensor.gaz_objectif_jour_kwh`, `sensor.gaz_economie_jour_kwh`,
  `sensor.gaz_economie_jour_pourcentage`, `sensor.gaz_ecart_objectif_jour`,
  `sensor.gaz_ratio_objectif_jour`, `sensor.gaz_economie_cumulee_mois_kwh`,
  `sensor.gaz_economie_cumulee_mois_eur`,
  `sensor.gaz_conso_moyenne_journaliere_mois`, `sensor.gaz_statut_economie`,
  `sensor.gaz_dju_jour`, `sensor.gaz_fraction_journee_ecoulee`,
  `sensor.gaz_intensite_energetique`, `sensor.gaz_part_ecs_pourcentage`,
  `sensor.gaz_part_chauffage_pourcentage`, `sensor.gaz_kwh_ecs_jour`,
  `sensor.gaz_kwh_chauffage_jour`, `sensor.gaz_cout_ecs_jour`,
  `sensor.gaz_cout_chauffage_jour`, `sensor.gaz_statut_ecs`.
- **Analytics** : `sensor.heating_kwh_per_dj`, `sensor.gaz_total_kwh_per_dj`,
  `sensor.heating_condensing_ratio`, `sensor.heating_short_cycles`,
  `sensor.heating_setpoint_gap`.
- **Supervision `hestiad`** : `sensor.hestia_heartbeat` (**UI uniquement** —
  le heartbeat de sécurité est sur WS, §6), `sensor.hestia_mode`
  (`shadow`/`active`), `sensor.hestia_uptime_seconds`,
  `sensor.hestia_vicare_writes_today`, `sensor.hestia_last_decision`,
  `sensor.hestia_heating_decision` (Lot 3 — voir ci-dessous),
  `binary_sensor.hestia_ecs_boost_active`.
- **Modèle thermique (Lot 1, lecture seule)** :
  `sensor.hestia_salon_thermal_model` et
  `sensor.hestia_chambre_thermal_model` (état `ready`/`learning`/
  `unavailable` ; attrs `h`, `k`, `c`, `s`, `tau_min`, `tau_off_min`,
  `mae_c_h`, `select_mae_c_h`, `heat_windows`, `idle_windows`, `q_now`,
  `outdoor_mean_c`, `min_per_deg_0c/5c/10c`, et diagnostics Lot 5 :
  `outdoor_spread_c` (spread `max − min` observé, garde `c` inchangée),
  `outdoor_spread_q2_c` (écart-type pondéré `q²` de `T_ext` pendant la
  chauffe, dérivé des équations normales du fit sélectionné — omis tant
  que `a11 ≤ 0`), `curve_min_spread_c` (`1.0`, seuil de rétention de `c`),
  `sun_seen` (`a44` du fit sélectionné, evidence solaire accumulée),
  `sun_min` (`1.0`, seuil de rétention de `s`), `no_effect_active`
  (booléen : surveillance « chauffe sans effet » en cours),
  `no_effect_minutes` (entier, minutes depuis le début de la surveillance
  — omis hors surveillance ou si l'horloge recule)), et
  `sensor.hestia_preheat_estimate` (état = minutes entières ou `unknown` ;
  attrs `mode` (`shadow`/`schedule`/`full`/`fixed_fallback`),
  `salon_adaptive_min`, `chambre_adaptive_min`, `boiler_preheat_min`,
  `fixed_min` (180), `safety_margin_min` (15), `target_c`, `outdoor_c`,
  `tracker_state`, `trigger_room`, `last_offset_min`, `hit_rate_pct`,
  `samples_count`, `recent_results`, `salon_optimal_stop_active`,
  `chambre_optimal_stop_active` (état réel de l'arrêt anticipé Lot 2,
  `false` en mode `shadow`), `inertia_shadow_decision` (Lot 3 :
  `none|stop|start|inertia_blocked_short_cycle|not_learned|outside_band` —
  décision d'inertie salon calculée **une seule fois** par
  `heating::evaluate_with_thermal` puis republiée à l'identique ici ;
  actionnée sur `demands.salon` **uniquement** en mode `full`, simple
  observation en `shadow`/`schedule`). Tout attribut
  optionnel non fini ou absent est
  **omis** (jamais `NaN`/`inf`/`null`).
- **Alerte « chauffe sans effet » (Lot 5)** : la surveillance `no_effect`
  (voir domain-rules.md §8) émet `thermal_no_effect_salon` /
  `thermal_no_effect_chambre` en sévérité `Warning` (titre
  « Chauffage sans effet (Salon|Chambre) », message FR avec hausse réelle /
  attendue et extérieur moyen). Routage shadow explicite :
  `thermal_no_effect_salon` → domaine `heating`,
  `thermal_no_effect_chambre` → domaine `trv` — muet iPhone/Telegram en
  shadow (log + Discord `[SHADOW]`), alerte réelle dès que le domaine
  correspondant est activé. Anti-spam 24 h.
- **Décision de chauffage explicable (Lot 3)** :
  `sensor.hestia_heating_decision` (icône `mdi:head-question-outline`) —
  état = raison `snake_case` stable parmi `frost`, `sensors_lost`,
  `preheating_return`, `away`, `demand_salon`, `demand_chambre`,
  `demand_both`, `inertia_stop`, `optimal_stop`, `cooldown_blocked`,
  `idle`, `unknown`. Attributs :
  - `label` : libellé français lisible (ex. `"Hors-gel prioritaire (< 8 °C)"`) ;
  - `blocked_until_ms` : timestamp epoch ms exact (`since_ms + required_ms`)
    quand `cooldown_blocked` bloque un changement de mode souhaité — calculé
    par le **même** `CooldownStatus` qui conditionne la commande, donc
    affichage et actionnement ne peuvent pas diverger ; omis sinon ;
  - `salon_target` / `bedroom_target` : cibles calculées (°C, finis) ; omis
    si absentes ou non finies ;
  - `absence_tier` : `present|short_outing|medium_away|long_away|forced_away|preheating_return` ; omis si absent ;
  - `inertia_decision` : chaîne de décision d'inertie unifiée (identique à
    `inertia_shadow_decision` de `sensor.hestia_preheat_estimate`) ; omis si absente ;
  - `salon_optimal_stop_active` / `chambre_optimal_stop_active` : booléens
    (toujours présents) ;
  - `preheat_start` : ISO-8601 Europe/Paris (ex. `2026-12-23T15:00:00+01:00`)
    = `return_expected_ms - boiler_preheat_before_ms` ; **omis sauf si**
    `presence.someone_home == Some(false)` **et** le retour n'est pas périmé
    (`now_ms <= return_expected_ms + PREHEAT_AFTER_MS`, grâce post-retour de
    2 h) — une vielle date n'est jamais publiée maison présente (Lot 5) ;
    omis aussi si le retour est inconnu ou le timestamp non représentable.
  La raison est calculée dans la **même passe** que `desired_mode` et
  `commands` (zéro dérive). Précedence : `frost` > `sensors_lost` >
  `cooldown_blocked` > `preheating_return` > `away` (absent et ne chauffe
  pas) > `demand_*` > `inertia_stop` (mode `full` uniquement) >
  `optimal_stop` > `idle` > `unknown`. `sensor.hestia_last_decision` et
  `sensor.hestia_preheat_estimate` sont **inchangés**.
- **Risque de moisissure DIN 4108-2 (optionnel, par pièce configurée)** :
  pour chaque pièce dont l'entité d'humidité est configurée
  (`HESTIA_*_HUMIDITY_ENTITY` non vide) — et **uniquement** pour elle —
  `sensor.hestia_<pièce>_surface_humidity` (unité `%`,
  `device_class: humidity`, `state_class: measurement`, icône
  `mdi:water-percent` ; payload = `RH_mur` à 2 décimales ou **`None`**
  (état HA `unknown`, évitant le `ValueError` du littéral `unknown` sur un
  capteur numérique) ; attrs `wall_temp_c`, `dew_point_c`, `room_temp_c`, `room_rh_pct`,
  `outdoor_c`, `f_rsi`, `risk_active`, `above_minutes` — tout attribut
  absent ou non fini est **omis**) et
  `binary_sensor.hestia_<pièce>_mold_risk` (`device_class: moisture`,
  icône `mdi:mushroom-outline` ; `on`/`off`, ou **`None`** — payload
  `PAYLOAD_NONE` HA → `unknown` — quand la sonde est absente ou en perte
  > 20 min avec `!active`, jamais un faux `off` rassurant). Une pièce
  désactivée (`""`) n'enregistre **aucune** de ces deux entités.
- **Compatibilité Alexa conservée** (republiées sous les mêmes IDs) :
  `sensor.temperature_exterieure_moyenne_24h`,
  `binary_sensor.chute_temperature_chambre`,
  `binary_sensor.chute_temperature_salon`.

**Dégradation sans état retained obsolète** : horloge invalide →
`binary_sensor.hestia_ecs_boost_active = unavailable` et les **43 capteurs gaz**
à `unknown`, sans commande ni mutation d'état. Les floats non finis ne sont
jamais publiés comme `NaN`/`inf` : état `unknown`/`unavailable`, attributs
dérivés omis, et refus avec le nom du champ avant persistance JSON.

**Métriques** : `HESTIA_CORRECTED_METRICS=true` (défaut) additionne les
`ref_kwh` quotidiens du mois et unifie la condensation à 54/60 °C ; `false`
reprend la formule legacy et l'échelle brute commune 45/50/55 °C →
98/94/90/80 %. `sensor.heating_short_cycles` suit le compteur interne de
télémétrie, pas le read-back de sa propre publication.

## 6. Heartbeat & watchdog (anti-split-brain)

- **Heartbeat de sécurité** : `input_datetime.hestia_heartbeat` mis à jour
  toutes les **60 s via l'API WS HA** (`input_datetime.set_datetime`) — le
  **même canal que les commandes**. Si Mosquitto plante alors que WS et
  `hestiad` sont sains, le watchdog **ne déclenche pas**.
- **`sensor.hestia_heartbeat` (MQTT)** : publié pour la **supervision UI
  uniquement**, jamais utilisé par le watchdog.
- **Watchdog HA** (`ha/hestia_watchdog.yaml`, package autonome) :
  `input_boolean.hestia_watchdog_active` n'a **pas d'`initial:`** : HA
  restaure l'état persisté après un redémarrage ou une coupure de courant
  (incident 29/12) — **off** uniquement à la première création de l'entité ;
  `hestia_degraded_mode` n'a **pas d'`initial:`** et survit donc à un reboot
  HA. Si le heartbeat est silencieux **> 300 s**, `unavailable`/`unknown`/
  `none`/vide, ou futur de **> 60 s**, évaluation sur `time_pattern: "/15"`
  avec garde **anti-spam ≥ 840 s** :
  1. passe `input_boolean.hestia_degraded_mode` à `on` (→ `hestiad` **suspend
     toutes ses écritures**) ; la notification `critical` est en
     `continue_on_error` et ne peut pas bloquer le repli thermique ;
  2. **toute sonde invalide est traitée avant les seuils numériques** et ne
     commande **jamais le TRV** : les deux explicitement
     `unavailable`/`unknown` → `forcedNormal` **17 °C** ; sonde unique invalide
     ou autre état non numérique → `forcedNormal` **18 °C**, sans TRV ;
  3. avec **deux sondes numériques** : l'une < **8 °C** → `forcedNormal`
     **18 °C** ; `thermo_2 < 17 °C` ou `thermo_1 < 15,5 °C` → `forcedNormal`
     **18 °C** ; `thermo_2 ≥ 18 °C` et `thermo_1 ≥ 16,5 °C` → `dhw` ;
     la zone grise numérique restante → `forcedNormal` **18 °C** ;
  4. **respecte `input_boolean.securite_vanne_chambre_bloquee`** dans toutes
     les branches qui pourraient ouvrir le TRV : jamais
     `climate.thermostat1 = 20 °C` si le verrou est `on` ;
  5. **rétablissement** uniquement après **deux timestamps de heartbeat
     distincts et frais** (`second > first`, fraîcheur ≤ **90 s**), puis
     `hestia_degraded_mode` → `off` + notification, laissant `hestiad`
     resynchroniser proprement.

## 7. Commandes UI → `hestiad`

- **Événement HA dédié** `hestia_command` avec `action` :
  `ecs_boost_1h`, `ecs_boost_cancel`, `rearm_trv_lock`,
  `reset_thermal_salon`, `reset_thermal_chambre`. Émis par les scripts
  proxies de `ha/hestia_helpers.yaml` (**zéro appel ViCare** côté script).
- **Topics MQTT** `hestia/cmd/#` (mêmes actions) — messages `retained`
  rejetés (§4.1).
- **`reset_thermal_salon` / `reset_thermal_chambre`** (Lot 5) : réinitialisent
  le learner, la surveillance `no_effect` et le tracker de préchauffage de
  la pièce ciblée via `ThermalState::reset_room` — consommés **avant**
  `thermal::build_context` dans `engine::evaluate`, donc le même tick
  observe l'état propre. Utilisable **sans arrêter le démon** (contrairement
  à la CLI `reset-thermal`, verrouillée par `InstanceLock`). Aucune
  commande chaudière/TRV/ECS/courbe n'est émise par ces événements.
- **`timer.hot_water_boost`** : miroir visuel unidirectionnel uniquement ;
  `hestiad` n'écoute **jamais** `timer.started`/`timer.cancelled` comme
  déclencheur de commande (élimine toute boucle d'événements). SQLite reste
  la seule source de vérité.

## 8. Ce qui reste dans HA (hors périmètre `hestiad`)

Intégrations matérielles/cloud (ViCare, ZHA, Gazpar, météo), `zone.home`,
plannings `.storage/schedule`, helpers UI de `ha/hestia_helpers.yaml`,
watchdog de `ha/hestia_watchdog.yaml`, `notify.mobile_app_iphone_de_loic`,
export InfluxDB, Alexa Smart Home, et les scripts Python offline
`hermes-scripts/` (conservés intacts ; leurs anomalies documentaires
connues — docstring `dhw_charging` obsolète, constante morte, `REPORT_DIR`
différent — sont hors scope).
