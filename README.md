# hestia — démon de régulation chauffage local (`hestiad`)

Démon **Rust** autonome qui remplace ~3 100 lignes d'automations YAML Home
Assistant pour piloter une chaudière **Viessmann Vitocrossal 300 CU3A** (codage
physique verrouillé **C5:48**), un robinet thermostatique Zigbee de chambre et
l'eau chaude sanitaire (ECS), en garantissant **un seul écrivain** par entité
matérielle et une sûreté de fonctionnement prioritaire.

Home Assistant reste le socle matériel, cloud et UI : ViCare, Zigbee/ZHA,
Gazpar, plannings, dashboards, Alexa, InfluxDB et notifications. `hestiad`
lui lit l'état par **WebSocket**, décide dans un **moteur pur déterministe**,
persiste dans **SQLite** et republie les capteurs calculés par **MQTT
Discovery** sur le broker Mosquitto existant.

## Principes verrouillés

- **Sûreté d'abord** : lectures strictes `SensorReading` (jamais de valeur par
  défaut silencieuse), hors-gel < 8 °C prioritaire, repli sondes perdues à
  17 °C, verrou radiateur bloqué persistant, mode dégradé HA qui **suspend
  toutes les écritures**.
- **Un seul écrivain** : contrôle granulaire par domaine
  (`HESTIA_CONTROL_DOMAINS` : `gas_factor, curve, ecs, aeration, heating, trv,
  mirror`, ou `none` en shadow) — jamais de double écriture YAML + Rust.
- **Heartbeat sur le canal des commandes** : `input_datetime.hestia_heartbeat`
  écrit toutes les 60 s **via WebSocket HA** (pas MQTT) → un watchdog HA
  minimal détecte un silence > 5 min sans split-brain si Mosquitto tombe.
- **Budget ViCare** : cache `in_flight_writes` (TTL 105 s), cooldowns, et
  disjoncteur quotidien `HESTIA_MAX_VICARE_WRITES_PER_DAY=200`.
- **Codage chaudière C5:48** appliqué physiquement sur la Vitotronic 200 ;
  partout dans le code, les labels et cette documentation.

## Architecture hybride

| Migre dans `hestiad` (Rust + SQLite) | Reste dans Home Assistant |
| --- | --- |
| Régulation salon/chambre, TRV, loi d'eau, ECS, aération | Intégrations ViCare / ZHA / Gazpar / météo |
| Télémétrie brûleur exacte, estimation gaz, analytics | Plannings `schedule.*`, helpers UI (`ha/hestia_helpers.yaml`) |
| État interne, cooldowns, verrous (SQLite, epoch ms INTEGER) | Watchdog de sécurité (`ha/hestia_watchdog.yaml`) |
| Publication MQTT Discovery des capteurs calculés | Dashboards, Alexa, InfluxDB, notify, `hermes-scripts/` (Python offline inchangé) |

## Démarrage rapide

```bash
# Build statique portable (cible LXC Proxmox)
cargo build --release --target x86_64-unknown-linux-musl

# Tests déterministes (FakeClock, zéro réseau, < 2 s)
cargo test --all-features

# Vérification de configuration sans effet de bord
hestiad --check-config

# Exécution (configuration par variables d'environnement, voir .env.example)
cp .env.example /etc/hestia/hestiad.env   # puis éditer les secrets
systemctl enable --now hestiad
```

Le déploiement complet (LXC dédié, units systemd durcies, secrets, logs,
sauvegardes, rollback < 2 min) est documenté dans
**[docs/operations.md](docs/operations.md)**.

## Structure du dépôt

```text
.env.example              Gabarit de configuration documenté (zéro secret)
deploy/                   Units systemd (hestiad, backup oneshot + timer 03:15)
ha/                       Packages HA cibles : watchdog + helpers
migrations/0001_init.sql  Schéma SQLite versionné
docs/                     architecture, domain-rules, ha-contract, operations
src/                      domain/ (moteur pur), store/ (acteur SQLite), ha/, notify/
tests/                    Replays d'incidents historiques, shadow, récupération store
```

## Commandes

```bash
hestiad run                         # démon (commande par défaut)
hestiad --check-config              # validation hors ligne, sans réseau ni SQLite
hestiad seed-from-ha                # seed Phase 1 depuis HA (connexion WS volontaire)
hestiad report-shadow               # synthèse locale de shadow_diff_log
hestiad report-thermal              # modèles thermiques persistés + diagnostics
hestiad reset-thermal salon         # reset de l'état thermique persisté (démon arrêté)
hestiad backfill-month --days 60 --dry-run  # plan InfluxDB sans modifier SQLite
hestiad backfill-month --days 60    # import apply, verrouillé contre le démon
hestiad backup --out /path/hestia.db # VACUUM INTO + contrôle d'intégrité de la copie
hestiad dump-state                  # JSON local de safety_locks + kv_state
```

`reset-thermal <salon|chambre|all>` réinitialise le learner, la surveillance
« chauffe sans effet » et le tracker de préchauffage de la ou des pièces
ciblées (verrou `InstanceLock` : arrêter `hestiad-user.service` d'abord) ;
l'équivalent UI `reset_thermal_salon` / `reset_thermal_chambre`
(`hestia_command` / MQTT `hestia/cmd/#`) fonctionne sans arrêter le démon.

`backfill-month` requiert `INFLUX_URL` + `INFLUX_TOKEN` (`INFLUX_ORG` et
`INFLUX_BUCKET` sont optionnels). Sans `--since`/`--days`, il traite le mois
Paris courant avant aujourd'hui ; `--since AAAA-MM-JJ` choisit une date de
début et `--days N` exactement N jours passés. `--dry-run` ouvre SQLite en
lecture seule sans verrou ni migration. En mode apply, `<sqlite_path>.lock`
exclut le démon et tout autre backfill. `--overwrite-existing` reconstruit toute
la ligne dès qu'une date est couverte par au moins une des sept séries, même une
série périphérique : les données sans série prendront leurs défauts `0`/`None`.
Toujours vérifier le range avec `--dry-run` avant cette option destructive.

## Documentation

- **[docs/architecture.md](docs/architecture.md)** — flux, machines à états,
  schéma SQLite, résilience.
- **[docs/domain-rules.md](docs/domain-rules.md)** — spécification physique et
  thermique complète (C5:48, chauffage, TRV, ECS, aération, gaz).
- **[docs/ha-contract.md](docs/ha-contract.md)** — contrat exhaustif
  HA ↔ `hestiad` : entités lues, services appelés, publication MQTT Discovery,
  watchdog.
- **[docs/operations.md](docs/operations.md)** — exploitation : build musl,
  systemd, secrets, logs, backups `VACUUM INTO`, migration Mosquitto zéro
  impact, rollback, nettoyage Phase 4.

**Règle de maintenance :** tout changement d'une constante dans
`src/domain/*.rs` ou d'une entité dans `src/ha/` impose la mise à jour de la
section correspondante de `docs/` dans le même commit.

## Migration progressive (résumé)

Phase 0 socle + doc → Phase 1 **shadow** ≥ 3 jours réels (parité, 0 divergence
de sécurité) → Phase 2 télémétrie/gaz → Phase 3 régulation par paliers
(`3a` loi d'eau, `3b` ECS, `3c` aération, `3d` chauffage/TRV, `3e` watchdog) →
Phase 4 nettoyage YAML. Détail et critères de sortie dans
[docs/operations.md](docs/operations.md).

---

Statut : implémentation locale **Phase 0 + Phase 1** présente, avec moteur
déterministe, faux clients et tests de récupération SQLite. La validation sur
une installation HA réelle (shadow ≥ 3 jours, puis paliers 2–4) reste une
activité opérateur ; elle n'est pas prétendue ici. `fichierha/` (snapshot local
HA contenant des secrets) est exclu de Git et ne doit jamais être commité.
