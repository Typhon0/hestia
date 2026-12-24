# Exploitation de `hestiad`

Déploiement, secrets, logs, sauvegardes, migration broker et rollback.
Cible : **nouveau LXC Proxmox dédié** + **systemd** (décision D-Q1), binaire
statique, utilisateur fixe `hestia`. Le codage physique de la chaudière est
**verrouillé à C5:48** partout (code, labels, documentation).

## 1. Build statique `x86_64-unknown-linux-musl`

Build portable sans erreur `glibc` quel que soit l'OS du LXC :

```bash
rustup target add x86_64-unknown-linux-musl
cargo build --release --target x86_64-unknown-linux-musl
# Alternative : build natif dans un environnement identique à l'OS du LXC.
file target/x86_64-unknown-linux-musl/release/hestiad   # doit dire « statically linked »
```

Installation sur le LXC :

```bash
install -m 0755 target/x86_64-unknown-linux-musl/release/hestiad /usr/local/bin/hestiad
# Utilisateur système dédié (jamais root, jamais DynamicUser) :
useradd --system --home /var/lib/hestia --shell /usr/sbin/nologin hestia
install -d -o hestia -g hestia /var/lib/hestia /var/backups/hestia /etc/hestia
```

Mise à jour / rollback binaire : remplacement atomique `mv` puis
`systemctl restart hestiad` (< 2 s).

## 2. Units systemd

Fichiers fournis dans `deploy/` :

| Fichier | Rôle |
| --- | --- |
| `hestiad.service` | Démon principal : `User=hestia`, `Group=hestia`, `StateDirectory=hestia` (`/var/lib/hestia`), `ProtectSystem=strict`, `NoNewPrivileges=yes`, `PrivateTmp=yes`, `ProtectHome=yes`, `EnvironmentFile=/etc/hestia/hestiad.env`, `ExecStart=/usr/local/bin/hestiad run` |
| `hestiad-backup.service` | Oneshot de sauvegarde, **également `User=hestia`** (jamais root) |
| `hestiad-backup.timer` | Déclenchement quotidien **vers 03:15** (`Persistent=true`) |
| `hestiad-user.service` | Exécution locale persistante **sans CT** via `systemd --user` et `scripts/run_local.sh` |

```bash
install -m 0644 deploy/hestiad.service deploy/hestiad-backup.service deploy/hestiad-backup.timer /etc/systemd/system/
systemctl daemon-reload
systemctl enable --now hestiad.service
systemctl enable --now hestiad-backup.timer
```

> Ne pas utiliser `DynamicUser=yes` : il provoque des `Permission denied`
> sur des `ReadWritePaths` arbitraires. L'utilisateur `hestia` est fixe.

### Exécution locale sans CT

```bash
cargo build --release
scripts/run_local.sh                 # shadow soak ou production locale

# Exécution persistante facultative via systemd --user :
loginctl enable-linger "$USER"
systemctl --user enable --now hestiad-user.service
journalctl --user -u hestiad-user.service -f
```

`scripts/run_local.sh` source `.env` sans afficher les valeurs, force
`HESTIA_SQLITE_PATH` vers `HESTIA_LOCAL_DB` si défini, sinon vers
`<dépôt>/hestia-shadow.db` (jamais le chemin système `/var/lib/hestia` hérité du
fichier), valide `--check-config`, puis exécute `hestiad run`.
`deploy/hestiad-user.service` utilise `Restart=on-failure`, `RestartSec=5` et
journald ; ajuster `%h/repos/hestia` si le clone est ailleurs. Ce unit utilisateur
ne contient pas `DynamicUser=yes`.

## 3. Secrets

- **Uniquement par variables d'environnement** dans
  **`/etc/hestia/hestiad.env`** (`root:hestia`, `chmod 0640`), jamais dans
  Git. Gabarit documenté : **`.env.example`** (noms de variables verrouillés,
  zéro secret réel).
- Variables secrètes : `HA_TOKEN` (token long-lived **dédié** à `hestiad`),
  `MQTT_USER`/`MQTT_PASS`, `DISCORD_WEBHOOK_URL`, `TELEGRAM_BOT_TOKEN`,
  `INFLUX_TOKEN`.
- `config.rs` **masque systématiquement** ces valeurs dans les logs et le
  `Debug` ; les URL avec identifiants embarqués sont refusées à la validation.
- `scripts/cutover.sh` lit `.env` ou l'environnement sans afficher les secrets ;
  son `preflight` exige notamment un `DISCORD_WEBHOOK_URL` **non vide** et ne
  rejoue jamais les sorties capturées des processus dans les logs.
- Rotation : remplacer la valeur dans `hestiad.env` puis
  `systemctl restart hestiad`. Révoquer l'ancien token côté HA / broker /
  fournisseur du webhook.
- ⛔ Le snapshot local `fichierha/` contient des secrets (`.env`,
  `secrets.yaml`, jeton InfluxDB en clair dans `HERMES_INSTRUCTIONS.md`) :
  il est **exclu de Git** (`.gitignore`) et ne doit jamais être commité ni
  copié dans `docs/`. **Action recommandée** : révoquer/rotater le jeton
  InfluxDB exposé s'il est encore actif.

## 4. Logs

- Logs **structurés JSON sur stdout**, collectés par **journald** (rotation
  native) : `journalctl -u hestiad -f`, `journalctl -u hestiad --since "1 h ago"`.
- Niveau filtré par `RUST_LOG` (défaut conseillé `info`).
- Champs obligatoires : `ts`, `level`, `module`, `active_domains`, `tick_id`,
  `decision`, `reason`, `vicare_writes_today`, `latency_ms`.
- Audit des écritures : table SQLite `action_log` (domaine, service, entité,
  outcome `ok` / `shadow_noop` / `in_flight_skipped` / `skipped_quota` /
  `suspended_watchdog` / `error` / `timeout`, raison).

## 5. Sauvegardes SQLite (`VACUUM INTO`)

- Le timer quotidien (vers **03:15**, avant la purge de 03:30) exécute
  `hestiad-backup.service`, **en tant que `User=hestia`** :

  ```ini
  ExecStart=/bin/sh -c '/usr/local/bin/hestiad backup --out /var/backups/hestia/hestia-$(date +%%F).db'
  ```

  → produit `/var/backups/hestia/hestia-AAAA-MM-JJ.db`.
- La sauvegarde utilise **`VACUUM INTO` via l'acteur SQLite dédié** : copie
  cohérente à chaud en WAL, et **aucun fichier `-wal`/`-shm` ne passe en
  `root:root`** (c'est toute la raison du `User=hestia` sur le oneshot).
  La commande vérifie ensuite **le fichier de destination**, sur un thread
  bloquant dédié, via une connexion SQLite **`read-only` + `immutable=1`** :
  `PRAGMA integrity_check`, version `schema_meta = 1` et présence des huit
  tables Hestia sont obligatoires. Cette vérification ne migre ni n'initialise
  l'artefact et ne crée aucun `-wal`/`-shm`. Le mode `immutable` suppose un
  fichier autonome : il est réservé à la copie `VACUUM INTO`, jamais à la base
  active accompagnée de ses sidecars.
- Rétention conseillée : **30 quotidiens + 8 hebdomadaires**, compression
  `zstd`/`gzip`, export vers Proxmox Backup Server / NAS. Le démon élague
  automatiquement les `hestia-AAAA-MM-JJ.db` de plus de 30 jours dans le
  répertoire de destination après chaque sauvegarde réussie.
- **Test de restauration documenté** (à exécuter après chaque changement de
  schéma) :

  ```bash
  sqlite3 /var/backups/hestia/hestia-$(date +%F).db "PRAGMA integrity_check;"
  # attendu : ok
  ```

### CT 127 — import historique InfluxDB v2 et verrou d'instance

Configurer la paire optionnelle `INFLUX_URL` + `INFLUX_TOKEN` (ainsi que
`INFLUX_ORG`/`INFLUX_BUCKET` si leurs valeurs par défaut ne conviennent pas).
Le token est masqué dans `Debug` et n'apparaît ni dans les erreurs ni dans les
logs. Avec le démon arrêté, la séquence de démarrage CT 127 est :

```bash
systemctl stop hestiad
hestiad seed-from-ha
hestiad backfill-month --days 60
systemctl start hestiad
```

`backfill-month` traite par défaut le mois Paris courant avant aujourd'hui ;
`--since AAAA-MM-JJ` et `--days N` (exactement N jours passés) sont mutuellement
exclusifs. Par défaut, les intervalles et estimations HA existants sont préservés
et seuls `avg_dju`, `ref_kwh`, `target_kwh` et `gazpar_kwh` absents sont complétés.
`--overwrite-existing` est **destructeur** : dès qu'une date est présente dans
au moins une des sept séries (même `outside_c` ou `dju` seule), toute la ligne est
reconstruite et les séries absentes prennent leurs défauts `0`/`None`. Seules
`gazpar_m3` et `converter_factor` sont conservées. Exécuter d'abord `--dry-run`
et vérifier le range ; ne pas utiliser cette option pour un simple enrichissement.

- `--dry-run` calcule et imprime le même plan sans verrou et sans créer ni migrer
  le fichier de base, grâce à `read-only` + `query_only`. Le contenu logique est
  inchangé ; SQLite peut toutefois créer ou exiger les sidecars `-wal`/`-shm` et
  un accès en écriture au répertoire pour lire une base en mode WAL. Sur un montage en
  lecture seule sans sidecars accessibles, la commande échoue explicitement ;
- en mode apply, le démon et le backfill détiennent un verrou OS non bloquant sur
  **`<sqlite_path>.lock`** (par exemple `/var/lib/hestia/hestia.db.lock`) pendant
  toute leur vie, y compris le shutdown SQLite. Il faut donc arrêter `hestiad`
  avant un apply ; le fichier peut rester après la sortie, le verrou OS est relâché ;
- la ligne de synthèse donne `inserted`/`enriched`/`skipped` et les sommes du
  range `début..aujourd'hui`, date du jour **exclue**. Un second apply identique
  ne réécrit aucune ligne.

## 6. Migration Mosquitto zéro impact

Le heartbeat de sécurité et les commandes de régulation passent par le
**WebSocket HA**. Les topics MQTT `hestia/cmd/#` sont seulement des commandes
UI optionnelles : couper ou basculer Mosquitto interrompt leur transport, mais
n'a **aucun impact** sur la boucle de régulation WS ni sur le watchdog
(zéro split-brain).

Procédure de bascule vers un nouveau broker :

1. Mettre à jour `MQTT_HOST`/`MQTT_PORT` (et credentials) dans
   `/etc/hestia/hestiad.env` ;
2. `systemctl restart hestiad` ;
3. à la reconnexion (`ConnAck`), `hestiad` **republie dans l'ordre** :
   `hestia/availability: online`, tous les payloads Discovery `retained`
   (mêmes `unique_id` stables, `default_entity_id` au format complet
   `<domain>.<object_id>`), puis les derniers états `retained` ;
4. HA rattache automatiquement les entités existantes : **aucun doublon
   `*_2`**, historique LTS/InfluxDB préservé.

Vérification post-bascule : aucune entité `sensor.*_2` /
`binary_sensor.*_2` dans `GET /api/states`, dashboards complets.

## 7. Rollback (< 2 min pour la régulation)

Les **miroirs passifs** (`input_datetime.vicare_last_mode_change` et
`input_boolean.securite_vanne_chambre_bloquee`) réveillent les automations YAML
avec les vrais cooldowns et le vrai verrou TRV. La procédure de rollback ciblé
utilise le même inventaire que la bascule (section 9) :

1. Si `hestia_degraded_mode` est `on`, rétablir le WS et attendre son effacement
   après **deux heartbeats distincts et frais** ; ne jamais forcer ce helper à
   `off`. Désactiver ensuite `hestia_watchdog_active` et arrêter `hestiad` ;
2. Vérifier la liste sans écrire, puis réactiver uniquement les domaines voulus :

   ```bash
   scripts/cutover.sh enable --domains <liste>
   scripts/cutover.sh enable --domains <liste> --apply
   ```

   `--domains all` est également disponible pour un rollback complet. Le script
   confirme chaque état `on` par une nouvelle lecture HA. Il refuse `--apply`
   si `hestia_degraded_mode == on`, sauf `--force` explicite à titre exceptionnel ;
3. Vérifier `climate.vitrocrossal_300_cu3a_heating` et les automations
   réactivées, puis surveiller les journaux avant de rendre la main à l'UI.

**Après la Phase 4** (2–4 min) : restaurer les fichiers depuis le tag Git HA
pré-Phase 4, restaurer l'état des cooldowns/verrou depuis le dernier backup
SQLite (`hestiad dump-state`), puis effectuer le **redémarrage complet de HA**
(`check_config` opérateur obligatoire avant restart).

## 8. Purge & rétention SQLite

Purge quotidienne à **03:30 Europe/Paris** (par `hestiad` lui-même) :
`temp_samples` 7 j, `binary_intervals` 90 j, `action_log` 90 j,
`shadow_diff_log` 30 j, `daily_energy` **illimité**.

## 9. Cutover local verrouillé & inventaire des 28 automations

### 9.1 Artefacts HA et lectures de contrôle

- `ha/hestia_cutover_delta.yaml` contient uniquement `hestia_takeover_active`,
  `hot_water_boost_cancel` et `rearm_trv_lock` : ce **delta** se déploie avec les
  packages legacy avant la bascule. Ne jamais le charger avec
  `ha/hestia_helpers.yaml`, qui est le **remplacement complet de Phase 4** et non
  un complément au delta ou aux legacy ;
- `ha/scripts_ecs_proxy_snippet.yaml` remplace uniquement `hot_water_boost_1h`
  dans `scripts.yaml` **lors de la bascule `ecs`**. Le relais
  `script.boost_eau_chaude_2_douches` vers `script.hot_water_boost_1h` est conservé ;
- `scripts/cutover.sh status` et `collisions` sont des lectures HA sans écriture.
  `disable`/`enable` sont des dry-runs par défaut ; seul `--apply` appelle les
  services HA puis relit les états pour confirmation.

### 9.2 Inventaire exact par `ControlDomain`

- **gas_factor (4)** : `automation.gazpar_memorisation_facteur_conversion_pcs`,
  `automation.gaz_alerte_surconsommation_en_absence_20_kwh`,
  `automation.gaz_alerte_surconsommation_ou_derive_ecs`,
  `automation.vitrocrossal_alerte_court_cycle` ;
- **curve (2)** : `automation.loi_d_eau_auto_tuning_dynamique`,
  `automation.loi_d_eau_auto_calibration_pente_grand_froid` ;
- **ecs (8)** : `automation.ecs_activation_plage_soir_19h`,
  `automation.ecs_extinction_plage_nuit_jour_23h`,
  `automation.ecs_rattrapage_matinal_de_secours`,
  `automation.ecs_retablissement_au_retour_domicile`,
  `automation.ecs_synchronisation_consigne_au_demarrage`,
  `automation.ecs_alerte_defaut_de_chauffe`,
  `automation.cycle_anti_legionelle_hebdomadaire_ecs`,
  `automation.hot_water_boost_end` ;
- **aeration (2)** : `automation.detection_aeration_chambre`,
  `automation.detection_aeration_salon` ;
- **heating (7)** : `automation.gestion_chauffage_intelligente_vicare`,
  `automation.chauffage_activation_absence_prolongee_forcee`,
  `automation.chauffage_fin_absence_prolongee_forcee`,
  `automation.chauffage_enregistrement_heure_depart`,
  `automation.chauffage_enregistrement_heure_retour`,
  `automation.chauffage_prechauffage_anticipe_avant_retour`,
  `automation.chauffage_alerte_sondes_d_ambiance_indisponibles` ;
- **trv (5)** : `automation.synchronisation_sonde_externe_vanne_chambre`,
  `automation.alerte_batterie_et_anomalie_vanne_chambre`,
  `automation.securite_detection_radiateur_chambre_bloque`,
  `automation.securite_auto_rattrapage_vanne_chambre_cycle_5_25degc`,
  `automation.securite_rearmement_radiateur_chambre` ;
- **mirror (0)** : aucune automation à désactiver.

### 9.3 Preflight Go/No-Go

```bash
scripts/cutover.sh status
scripts/cutover.sh collisions
scripts/cutover.sh preflight
```

`preflight` ne renvoie 0 que si les sept contrôles passent : binaire et
`--check-config`, `DISCORD_WEBHOOK_URL` non vide, six helpers/scripts présents,
`hestia_degraded_mode == off`, historique `shadow_diff_log` ≥ 72 h, **0 épisode
persistant** dans `report-shadow`, et aucun `*_2` inattendu (seul l'orphelin
documenté est exempté). Chaque ligne
`[PASS]`/`[FAIL]` est explicite. Les épisodes de divergence utilisent le seuil de
150 s sans masquer les lignes brutes d'audit ; le nombre de collisions canoniques
reste affiché lorsque `HESTIA_PUBLISH_SHADOW_PREFIX=true`.

### 9.4 Séquence de bascule complète directe

1. **Backup d'abord** : sauvegarder la configuration HA par les moyens opérateur,
   puis SQLite vers une destination accessible, par exemple
   `hestiad backup --out /var/backups/hestia/hestia-$(date +%F).db` ;
2. Déployer le watchdog et le **delta** (pas `hestia_helpers.yaml` avec les
   legacy), puis faire valider/recharger HA par l'opérateur ;
3. Après un soak shadow ≥ 72 h, obtenir un `preflight` entièrement vert ;
4. Contrôler la liste puis désactiver les **28 automations** :

   ```bash
   scripts/cutover.sh disable --domains all
   scripts/cutover.sh disable --domains all --apply
   ```

5. Repérer la définition live de `script.hot_water_boost_1h` dans `scripts.yaml`
   **et/ou** le package legacy `heating_manager_bedroom.yaml`, puis la remplacer
   **à son emplacement** par le proxy `hestia_command`. Utiliser
   `ha/scripts_ecs_proxy_snippet.yaml` tel quel dans `scripts.yaml`, ou remplacer
   le bloc du package / supprimer l'ancien avant d'installer le snippet : jamais
   de double définition ni d'écritures ViCare directes résiduelles. Conserver le
   relais 2 douches ;
6. Modifier manuellement `.env`, sans afficher les secrets :

   ```ini
   HESTIA_CONTROL_DOMAINS=gas_factor,curve,ecs,aeration,heating,trv,mirror
   HESTIA_PUBLISH_SHADOW_PREFIX=false
   ```

7. Après revue de `scripts/cutover.sh collisions`, purger dans le registre HA les
   **66 collisions et orphelins verrouillés** avant la republication canonique ;
8. Redémarrer `hestiad` (`systemctl --user restart hestiad-user.service` en local,
   ou `systemctl restart hestiad` sur CT), vérifier les entités canoniques et
   l'absence de nouveaux `*_2`, puis seulement déclarer le takeover actif ;
9. Faire le **drill watchdog** : stop de 6 min → alerte et mode dégradé avec
   verrou TRV respecté ; rétablissement après deux heartbeats distincts et frais.
   Une coupure Mosquitto > 5 min ne doit provoquer aucun split-brain.

Pour un rollback ciblé, `--domains <liste>` reste disponible avec `enable` ; la
procédure et le guardrail degraded-mode sont détaillés en section 7.

## 10. Nettoyage Phase 4 (checklist)

1. Supprimer les anciens packages YAML désactivés
   (`heating_manager_bedroom.yaml`, `heating_curve_autotuning.yaml`,
   `vitrocrossal_telemetry.yaml`, `gaz_performance.yaml`,
   `heating_analytics.yaml`) — ne restent que `hestia_helpers.yaml`,
   `hestia_watchdog.yaml`, `.storage/schedule` et les `utility_meter` Gazpar.
2. **Retirer tout `initial:`** des `input_number` utilisateur conservés dans
   `hestia_helpers.yaml` (ils réinitialisaient les réglages à chaque reboot
   HA) — déjà appliqué dans le fichier fourni.
3. **Alexa** : retirer `input_number.hot_water_boost_restore_temp` de la
   section `alexa:` de `configuration.yaml` — réf.
   `fichierha/configuration.yaml:59` (l'entité est supprimée ;
   `sensor.temperature_exterieure_moyenne_24h` et
   `binary_sensor.chute_temperature_*` restent exposés, republiés par MQTT
   Discovery sous les mêmes IDs).
4. **Dashboard salon** : supprimer/nettoyer les 3 cartes legacy
   `climate.smart_*` (`climate.smart_radiator_thermostat_bureau`,
   `climate.smart_thermostat_salon`,
   `climate.smart_radiator_thermostat_chambre`) dans `salon_dashboard.yaml` —
   réf. `fichierha/salon_dashboard.yaml:178,221,257`.
5. Mettre à jour `maison_energie_dashboard.yaml` vers
   `binary_sensor.securite_vanne_chambre_bloquee` +
   `script.rearm_trv_lock`, puis supprimer
   `input_boolean.securite_vanne_chambre_bloquee` — réf.
   `fichierha/maison_energie_dashboard.yaml:435,439,609` (le miroir Phase 3 a
   protégé le rollback jusqu'ici).
6. Suppression manuelle de `fichierha/` par l'utilisateur quand souhaité
   (jamais commitée).
7. Mise à jour finale de `README.md` et `docs/*.md`, tag Git `v1.0.0`.

## 11. Commandes de vérification (opérateur)

```bash
cargo fmt --check && cargo clippy --all-targets -- -D warnings && cargo test --offline
bash -n scripts/cutover.sh scripts/run_local.sh
hestiad --check-config                 # validation config sans effet de bord
scripts/cutover.sh status              # lectures HA, aucune écriture
scripts/cutover.sh collisions
scripts/cutover.sh preflight           # Go/No-Go, aucune écriture HA
git status && git diff --staged        # audit : zéro .env, secrets.yaml, token
journalctl -u hestiad -f               # logs temps réel
systemctl list-timers hestiad-backup.timer
```

> Les validations HA (`POST /api/config/core/check_config`, rechargements,
> tests watchdog réels) et tout `disable`/`enable --apply` sont des **actions
> opérateur** exécutées sur le système live lors du cutover ou de la Phase 4 —
> jamais depuis ce dépôt ni par le démon.

## 12. Protocole de test manuel TRV mode externe (AVANT `HESTIA_TRV_FORCE_EXTERNAL=true`)

> [!CAUTION]
> **Risque sûreté** : la détection de vanne bloquée (incident 19–20/12) utilise
> `climate.thermostat1.current_temperature` comme proxy du **corps de chauffe**
> (`anomaly_input` / `physical_rearm` dans `trv.rs`). On ne sait pas encore ce
> que rapporte l'Aqara E1 en mode `external`. Ce protocole détermine si le
> climate affiche la valeur externe (⇒ détecteur aveugle ⇒ **ne pas activer**
> le flag avant le Lot 5, détection de vanne bloquée v2) ou garde la sonde
> interne (⇒ sûr à activer).

À exécuter sur le système live, pendant une période de chauffe :

1. **Noter** l'attribut `current_temperature` de `climate.thermostat1` **(A)**
   et la valeur de `sensor.thermo_1_temperature` **(B)**.
2. **Passer** `select.thermostat1_sensor` sur `external` (manuellement, via
   l'UI HA) et **écrire** `round(B)` dans
   `number.thermostat1_external_temperature_input`.
3. **Mettre** la cible du TRV à **25 °C** avec la chaudière chaude et la
   pompe ON pendant un cycle de chauffe, et **attendre 10–15 min**.
4. **Conclure** :
   - si **A suit B (±0,5 °C)** alors que le radiateur est chaud ⇒ le climate
     affiche la valeur **EXTERNE** ⇒ le détecteur de vanne bloquée devient
     aveugle ⇒ **ne PAS activer** `HESTIA_TRV_FORCE_EXTERNAL` avant que le
     Lot 5 (détection v2 sans sonde interne) soit livré ;
   - si **A monte nettement au-dessus de B** ⇒ le climate garde la sonde
     **INTERNE** ⇒ sûr à activer.

Après activation (flag `true` + domaine `trv` autorisé), vérifier dans
`action_log` : une écriture de valeur externe, puis un
`select_option(external)`, puis des rafraîchissements toutes les ~30 min ;
couper `thermo_1` plus de 30 min et vérifier le repli `internal` +
l'alerte `trv_sensor_fallback_internal`.

## 13. Mutation testing (`cargo-mutants`) — Lot 2

Outillage : `.cargo/mutants.toml` (scope `src/domain/**`, tests `--all-features`,
timeout min 20 s, exclusions `exclude_re` justifiées) + `scripts/mutants.sh`.
Formule de score, cible (≥ 80 % par fichier et global), cliquet et journal de
triage : [mutation-baseline.md](mutation-baseline.md).

Installation (une fois, réseau, modifie `~/.cargo`) :

```bash
cargo install cargo-mutants --locked
```

Commandes courantes (depuis la racine du dépôt) :

| Commande | Effet |
| --- | --- |
| `scripts/mutants.sh list` | Mutants par fichier + total, sans build (3238 à date) |
| `scripts/mutants.sh file src/domain/heating.rs` | Mute un fichier, résultats dans `mutants.out/` |
| `scripts/mutants.sh safety` | Mute `heating` + `trv` + `ecs` + `curve` |
| `scripts/mutants.sh diff` | Mute seulement les lignes changées vs `origin/main` (repli `HEAD`) |
| `scripts/mutants.sh score` | Score global + détail par fichier depuis `mutants.out/` |
| `scripts/mutants.sh score mutants.out 80` | Idem + exit 1 si le score global < 80 % |

Points d'attention :

- **Disque** : `-j 1` en local, imposé par le script — chaque worker
  cargo-mutants copie l'arbre et construit son propre `target/` (~9,8 Go libres
  sur 83 Go). En CI : `-j 2` par shard.
- Les runs successifs rotent `mutants.out/` vers `mutants.out.old/` ;
  `mutants.out*/` est dans `.gitignore`. L'option `--output DIR` de
  cargo-mutants écrit dans `DIR/mutants.out/`.
- Codes de sortie cargo-mutants : **2** (mutants survivants) et **3** (timeouts)
  sont normaux pendant le triage — le script les signale en note sans échouer ;
  tout autre code non nul (usage, baseline en échec, diff invalide) est propagé.
- `file`/`safety` réécrivent `examine_globs` dans une config temporaire passée
  par `--config`, car cargo-mutants **unionne** le `--file` CLI avec le
  `examine_globs` du fichier de config (il ne l'intersecte pas) : `-f` seul ne
  restreindrait pas le scope. La ligne `examine_globs` de `.cargo/mutants.toml`
  doit rester sur une seule ligne (le `sed` du script en dépend).
- Boucle de triage : **max 3 passes par fichier**, tests ajoutés dans le module
  `#[cfg(test)]` du fichier concerné ; ordre et journal dans
  [mutation-baseline.md](mutation-baseline.md).

### CI

- `.github/workflows/ci.yml` — à chaque push/PR sur `main` : `cargo fmt --check`,
  `cargo clippy --all-targets --all-features -- -D warnings`,
  `cargo test --all-features` (toolchain stable ≥ MSRV 1.89, cache
  `Swatinem/rust-cache@v2`).
- `.github/workflows/mutation.yml` — hebdo (samedi 22:23 UTC) +
  `workflow_dispatch` (inputs `files`, `shards` défaut 8) : shards
  `cargo mutants --shard k/n -j 2`, artefacts conservés 90 j, job `report` qui
  fusionne les `{caught,missed,timeout,unviable}.txt`, écrit un résumé Markdown
  dans le job summary, uploads `mutation-report` et **passe au rouge si le score
  global descend sous le cliquet** de `mutation-baseline.md` (plancher 80 %).
  Jamais bloquant pour les PR (schedule/dispatch uniquement).
