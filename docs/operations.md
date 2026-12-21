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

```bash
install -m 0644 deploy/hestiad.service deploy/hestiad-backup.service deploy/hestiad-backup.timer /etc/systemd/system/
systemctl daemon-reload
systemctl enable --now hestiad.service
systemctl enable --now hestiad-backup.timer
```

> Ne pas utiliser `DynamicUser=yes` : il provoque des `Permission denied`
> sur des `ReadWritePaths` arbitraires. L'utilisateur `hestia` est fixe.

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
- Rétention conseillée : **14 quotidiens + 8 hebdomadaires**, compression
  `zstd`/`gzip`, export vers Proxmox Backup Server / NAS.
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

**Pendant les Phases 2–3** (anciens YAML encore présents) — grâce aux
**miroirs passifs** maintenus par `hestiad` (`input_datetime.vicare_last_mode_change`,
`input_boolean.securite_vanne_chambre_bloquee`), les automations YAML se
réveillent avec les **vrais cooldowns et le vrai verrou TRV** (pas de burst
ViCare ni de déverrouillage fantôme) :

1. **T+00 s** — si `hestia_degraded_mode` est `on`, ne pas arrêter le démon :
   rétablir le WS et attendre son effacement automatique après **deux
   heartbeats distincts et frais**. Ne jamais forcer ce helper à `off` ;
2. **T+15 s** — une fois le mode dégradé levé, désactiver seulement
   `input_boolean.hestia_watchdog_active`, puis `systemctl stop hestiad` ;
3. **T+30 s** — réactiver les automations YAML (script REST documenté +
   `POST /api/services/automation/reload`) ; la régulation repart à chaud en
   < 10 s (la télémétrie `history_stats` retirée en Phase 2 exige un
   redémarrage HA ~45 s, sans bloquer la régulation) ;
4. **T+60 s** — vérifier `climate.vitrocrossal_300_cu3a_heating` et
   `automation.gestion_chauffage_intelligente_vicare` (`state: on`).

**Après la Phase 4** (2–4 min) : les anciens packages YAML ayant été
supprimés, restaurer les fichiers depuis le tag Git HA pré-Phase 4, restaurer
l'état des cooldowns/verrou depuis le dernier backup SQLite
(`hestiad dump-state`), puis **redémarrage complet de HA** (`check_config`
obligatoire avant restart, exécuté par l'opérateur — jamais par le démon).

## 8. Purge & rétention SQLite

Purge quotidienne à **03:30 Europe/Paris** (par `hestiad` lui-même) :
`temp_samples` 7 j, `binary_intervals` 90 j, `action_log` 90 j,
`shadow_diff_log` 30 j, `daily_energy` **illimité**.

## 9. Phases de migration & critères de sortie

| Phase | Contenu | Critère de sortie |
| --- | --- | --- |
| **0** | Socle dépôt, doc, connexion WS, heartbeat 60 s, watchdog **inactif** (`off`) | `cargo test` vert ; `HESTIA_CONTROL_DOMAINS=none` ; 0 écriture ViCare/TRV |
| **1** | **Shadow** ≥ **3 jours réels** (≥ 1 charge ECS + 1 nuit + 3 minuits), publication `hestia_shadow_*`, `shadow_diff_log` | 0 crash, **0 divergence critique de sécurité**, écart énergie ≤ ±1 % (hors bug minuit HA), ≤ 50 écritures ViCare/j projetées |
| **2** | Bascule télémétrie/cycles/gaz ; `HESTIA_CONTROL_DOMAINS=gas_factor` ; purge du registre d'entités avant activation des `default_entity_id` | 3 passages de minuit propres, **zéro `*_2`**, dashboards complets, audit Python OK |
| **3a–3d** | Régulation par paliers : `curve` → `ecs` (planifier **juste avant un dimanche soir** pour valider l'anti-légionelle en direct) → `aeration` → `heating,trv,mirror` (en journée, présence physique) ; désactivation simultanée des YAML correspondants | Validation 24–48 h par palier ; zéro double écriture |
| **3e** | Activation watchdog (`hestia_watchdog_active=on`) ; test réel : stop `hestiad` **6 min** → notif + mode dégradé (verrou TRV respecté) ; coupure Mosquitto simulée > 5 min → **zéro split-brain** | Reprise propre après 2 timestamps de heartbeat distincts et frais (`second > first`, fraîcheur ≤ 90 s) |
| **4** | Nettoyage final (voir §10) | Tag `v1.0.0`, backup quotidien vérifié par restauration test |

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
   section `alexa:` de `configuration.yaml` (l'entité est supprimée ;
   `sensor.temperature_exterieure_moyenne_24h` et
   `binary_sensor.chute_temperature_*` restent exposés, republiés par MQTT
   Discovery sous les mêmes IDs).
4. **Dashboard salon** : supprimer/nettoyer les 3 cartes legacy
   `climate.smart_*` (`climate.smart_radiator_thermostat_bureau`,
   `climate.smart_thermostat_salon`,
   `climate.smart_radiator_thermostat_chambre`) dans `salon_dashboard.yaml`.
5. Mettre à jour `maison_energie_dashboard.yaml` vers
   `binary_sensor.securite_vanne_chambre_bloquee` +
   `script.rearm_trv_lock`, puis supprimer
   `input_boolean.securite_vanne_chambre_bloquee` (le miroir Phase 3 a protégé
   le rollback jusqu'ici).
6. Suppression manuelle de `fichierha/` par l'utilisateur quand souhaité
   (jamais commitée).
7. Mise à jour finale de `README.md` et `docs/*.md`, tag Git `v1.0.0`.

## 11. Commandes de vérification (opérateur)

```bash
cargo fmt --check && cargo clippy --all-targets -- -D warnings && cargo test --all-features
hestiad --check-config                 # validation config sans effet de bord
git status && git diff --staged        # audit : zéro .env, secrets.yaml, token
journalctl -u hestiad -f               # logs temps réel
systemctl list-timers hestiad-backup.timer
```

> Les validations HA (`POST /api/config/core/check_config`, rechargements,
> tests watchdog réels) sont des **actions opérateur** exécutées sur le
> système live aux phases 2–4 — jamais depuis ce dépôt ni par le démon.
