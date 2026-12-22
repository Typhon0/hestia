# Règles de domaine verrouillées

Spécification physique et thermique complète de l'installation. **Toute
modification d'une constante dans `src/domain/*.rs` impose la mise à jour de
cette page dans le même commit.** Les seuils ci-dessous reflètent le code
(`src/domain/`) et les décisions validées du plan.

## 0. Codage chaudière — C5:48

- Le codage physique de la Vitotronic 200 est réglé et **verrouillé à
  C5:48** (plancher chaudière). C'est la seule valeur de référence :
  code, labels, attributs publiés, tests et présente documentation
  mentionnent **C5:48** partout. Ne jamais réintroduire l'ancien codage.
- Conséquence métier : le regime loi d'eau publié est libellé
  **« Plancher C5:48 (Shift +4) »** et la coupure brûleur physique se situe
  autour de 52 °C de départ (utilisé par la télémétrie condensée).

## 1. Chauffage (`heating.rs`)

- **Hystérésis** : 0,4 °C ; epsilon de comparaison de consigne 0,05 °C.
- **Durées minimales** : chauffe min **15 min** (900 s) ; repos anti-rebond
  **45 min jour** (2 700 s) / **25 min nuit** (1 500 s) ; absence stop
  **10 min** / redémarrage **30 min** ; grâce `forced dhw` **120 s**.
- **Absences** (tiers) :
  - `< 2 h` : sortie courte, **pas de coupure** (inertie pierre de Jaumont) ;
  - `2–4 h` : salon **18 °C**, chambre éco **16 °C** ;
  - `≥ 4 h` : salon **16 °C**, chambre **14 °C**
    (`input_number.heating_chambre_away`, décision 14,0 °C) ;
  - absence **forcée** : salon 16 °C, chambre 14 °C, ECS coupée (10 °C) ;
  - **préchauffage** : fenêtre retour prévu **[-2 h, +3 h]**, déclenché 3 h
    avant le retour (`input_datetime.chauffage_retour_prevu`).
- **Hors-gel** : toute sonde pièce **< 8,0 °C** → bypass immédiat de tous les
  cooldowns et du quota, `forcedNormal`. Prioritaire sur tout le reste.
- **Sondes perdues** : si les deux sondes d'ambiance sont invalides →
  `sensors_lost`, repli **`forcedNormal` 17 °C** (jamais `dhw`, jamais 0) +
  alerte mobile après **30 min**. Sonde chambre seule perdue : le salon
  continue normalement, alerte chambre après 30 min.
- **Consigne ViCare** : plancher uniforme **≥ 19,0 °C**, boost déficit
  plafonné à **21,0 °C** (20,0 °C pour les petits écarts), **`post_ecs_hot`
  15 min** : après une charge ECS, la consigne ViCare est plafonnée à 19 °C
  tant que `t < 15 min` et départ > 50 °C.
- **Sync sonde externe TRV** migrée dans `hestiad` (évite une écriture
  Zigbee silencieuse oubliée) — voir §2.

## 2. Robinet thermostatique chambre — TRV (`trv.rs`)

- **Actionneur pur** : hystérésis dédiée **0,35 °C à l'ouverture** (depuis
  l'état fermé) et **0,05 °C à la fermeture** (depuis l'état ouvert) ; cible
  ouverte **25 °C**, cible fermée = consigne − 2,0 °C (plancher **12 °C**).
- **Anti-battement** : **20 min** (1 200 s) hors urgence ; toute écriture
  exige `abs(Δ) > 0,05 °C`.
- **Puits thermique** :
  - **urgence** : ≥ **5 allumages brûleur/h** → ouverture forcée (conservé) ;
  - **normal** : **désactivé par défaut**
    (`HESTIA_PUITS_NORMAL_ENABLED=false`, décision D-Q5a), configurable.
- **Sécurité radiateur bloqué** (incident 19–20/12) :
  - compteur `accumulated_hot_ms` = temps **effectif** chaudière chaude :
    incrémenté uniquement si `boiler_t ≥ 32 °C`, pompe `on`, hors DHW,
    TRV ≥ **24 °C**, chambre et corps de chauffe froids
    (`< max(chb_t + 1,5 ; 18,0 °C)` — seuil corps froid **dynamique**) ;
  - une baisse transitoire `< 32 °C` **met en pause** le compteur **sans le
    réinitialiser** ; seul un retour `< 32 °C` **continu ≥ 10 min** (ou la
    fin de la demande de chauffe) le remet à zéro — immunité au clignotement
    de `boiler_t` ;
  - **auto-rattrapage non bloquant à 15 min effectives** (900 000 ms, max
    **1×/h**) : état `AutoRecovering`, séquence **5 °C → 20 s → 25 °C**
    pilotée par `resume_at_ms` (**zéro `sleep`** dans la boucle) ;
  - **verrouillage à 35 min effectives** (2 100 000 ms) : état `Locked`,
    appel chambre coupé, miroir `input_boolean.securite_vanne_chambre_bloquee`
    écrit pour le dashboard et le rollback ;
  - **réarmement bloqué en absence** (pas de réarmement temporisé sauvage) ;
    réarmement immédiat si corps > 18,0 °C / chambre > 16,5 °C / piles >
    30 % ; **rappel mobile au retour**.
- **Surveillance matériel** : piles **< 2 350 mV**, défaut de calibration
  (délai 15 min), alarme de vanne ; anti-répétition d'alerte 24 h.
- **Sync sonde externe** (`number.thermostat1_external_temperature_input`,
  entier 0..55) si `select.thermostat1_sensor == external` : hystérésis
  **±0,7 °C** autour du dernier entier envoyé + cooldown **15 min**
  (anti-drain des piles Aqara E1 autour de 18,49 ↔ 18,51 °C).

## 3. Loi d'eau (`curve.rs`)

- **Shift +4 fixe** toute l'année (plancher **C5:48**) ; anti-rebond
  **2 h** (7 200 s) ; **pause pendant `dhw_charging`**. Jamais abaissé à
  +2 ni monté à +6/+8.
- **Auto-calibration de pente** une fois par jour à **20h30 Europe/Paris**,
  uniquement si : `T_ext ≤ -1,0 °C`, présence, `salon_target ≥ 18,5 °C`,
  erreur `±0,8 °C` ; plage **[1,1 ; 1,3]** par pas de 0,1 ; anti-rebond
  **20 h** (72 000 s).
- **Conseil loi d'eau** publié sur `sensor.vitrocrossal_conseil_loi_d_eau`
  **avec les attributs `recommandation_action` et `zone_climatique`**
  (lus par le dashboard `maison_energie_dashboard.yaml` — impérativement
  préservés), ainsi que `sensor.vitrocrossal_depart_recommande_loi_d_eau`,
  `sensor.regime_loi_d_eau` et `sensor.statut_chauffage_global`.
- Le `mode: restart` résiduel de l'ancien YAML est éliminé par la boucle
  séquentielle mono-thread de décision.

## 4. Eau chaude sanitaire — ECS (`ecs.rs`)

Machine à états : `Off (10 °C)`, `EveningCharge (50 °C)`,
`AntiLegionellaActive (60 °C)`, `BoostActive`, `LateReturnRecharge`,
`MorningCatchup`.

- **Plage du soir 19h00–22h00** : cible **50 °C** (off à 10 °C le reste du
  temps).
- **Extinction anticipée `first_charge_done`** : si `dhw_charging` passe
  `on → off` entre **19h05 et 22h00** avec ballon **> 48 °C** et cible
  < 55 °C → passage à `Off` sans relance ; flag persisté
  `first_charge_done_date` (date Europe/Paris).
- **Anti-légionelle hebdomadaire** : dimanche **19h00–20h30**, cible
  **60 °C** ; à 20h30 on ne coupe à 10 °C que si `dhw_target > 55` **et**
  ballon **> 54 °C** ; sinon **60 °C maintenu jusqu'à > 54 °C** puis coupure.
  **Hard-stop absolu à 22h00** (10 °C inconditionnel) ; si la cible n'est pas
  atteinte → flag `ecs_rattrapage_legionelle` + alerte **critical**.
- **Retour tardif / nocturne** : entre **21h15 et 06h30**, recharge de
  **45 min**.
- **Rattrapage matinal** : fenêtre **06h00–06h30**, conditionnel
  (flag `ecs_rattrapage_matinal_requis` persisté en SQLite).
- **Week-end absent** : skip si `input_boolean.ecs_coupure_weekend_absent`
  et absence ; rétablissement au retour (19h–21h15 et 21h15–06h30).
- **Boost manuel 1 h** (`ecs_boost_1h`) : **verrouillé entre 19h et 22h si
  une charge est active** ; autorisé si cible ≤ 44 °C et pas en charge. Fin
  d'un boost après `first_charge_done` (ex. 20h50) → **retour `Off (10 °C)`
  sans relancer** `EveningCharge`.
- **`timer.hot_water_boost`** : miroir visuel Lovelace uniquement
  (`timer.start`/`timer.cancel` appelés par `hestiad`) — **jamais** lu comme
  entrée de commande. SQLite est la seule source de vérité du boost.

## 5. Aération (`aeration.rs`)

- **Fenêtre glissante de 360 s ancrée** au dernier échantillon
  `≤ now − 360 s` (+ tous les échantillons suivants) : finit les faux
  négatifs après une période stable avant l'ouverture de la fenêtre.
  **Sans ancre, pas de gradient** (minimum 3 échantillons).
- **Gradients seuils** : chambre **−0,0050 °C/s**, salon **−0,0017 °C/s**.
- **Double garde** (bug legacy corrigé) : la détection **et** la pause ne
  s'appliquent que dans **[08h00 ; 21h00[ Europe/Paris**, avec le planning
  **chambre `off`** (`schedule.schedule_chauffage_chambre`) et le planning
  **salon `on`** (`schedule.schedule_chauffage_salon`).
- **Pause de 900 s (15 min)** persistée dans l'état moteur
  (`aeration_*_until_ms`) — survit aux redémarrages ; zéro faux positif la
  nuit ou au reboot HA.
- Échantillonnage sur `state_changed` **et** à chaque tick 60 s. Seules les
  lectures `Valid` **finies** sont enregistrées : `NaN` et les infinis ne
  deviennent jamais des températures. Les attributs optionnels `gradient` et
  `pause_until_ms` sont omis lorsqu'ils sont absents ou non finis, jamais
  publiés comme `null` JSON.

## 6. Gaz & télémétrie (`gas.rs`, `telemetry.rs`)

- **Puissance brûleur live** : courbe **Matrix 4,5–23,6 kW PCS**
  (`P(mod) = 4,5 + ((clamp(mod,18,100) − 18) / 82) × 19,1`).
- **Modèle d'estimation GRDF calibré** : croisière chauffage **8,0 kW**,
  **0,10 kWh par démarrage**, charge ECS **20,5 kW**.
- **Intervalles exacts** : `dhw_burner_s = duration(burner ∩ dhw_charging)`,
  `heat_burner_s = duration(burner \ dhw_charging)` — **garanti ≥ 0** même si
  `dhw_charging` reste `on` après l'arrêt brûleur ; découpage par **jour
  local Europe/Paris** (fin définitive de la désynchro des `history_stats` à
  minuit). Intervalles ouverts persistés (survivant au reboot).
- **Moyenne extérieure 24 h pondérée par le temps** (fonction en escalier
  ancrée à `now − 24 h`), persistée.
- **DJU résiliente** : conserve la **dernière moyenne 24 h valide** (jamais
  `0,0`) ; base `input_number.dju_base_temperature`.
- **Courbe diurne cumulative** de 25 points bornée **[0,05 ; 1,000]**
  (indépendante de la veille — pas de faux pic après un redoux brutal).
- **Référence / objectif** : `ref_j = 15,0 + 7,25 × DJU`,
  `objectif_j = 12,0 + 6,20 × DJU` ; **cumul mensuel exact des `ref_j` dans
  SQLite** (`daily_energy.ref_kwh`, métriques corrigées
  `HESTIA_CORRECTED_METRICS=true`).
- **Réconciliation Gazpar** J-1..J-3 indexée par `paris_date` (retard
  > 72 h → `Unavailable`) ; synchro de
  `input_number.gaz_converter_factor_kwh_m3` uniquement si le facteur GRDF
  **> 9,0** et différent (domaine `gas_factor`).
- **Alertes** : le soir à **22h15** si conso **> 130 %** de l'objectif ou ECS
  **> 1,4 h** ; en absence (maison vide ≥ 12 h, contrôles 18h00 et 22h15) si
  **> 20 kWh**.
- **Court-cycle** : alerte si **> 6 démarrages/h maintenus 15 min**, avec
  `dhw_charging == off` depuis **≥ 10 min** (aucune alerte pendant une charge
  ECS ni dans les 10 min qui suivent) ; anti-répétition **2 h**.
- **Statut de cycle** : optimal ≥ **18 min**, moyen ≥ **10 min**, sinon
  court. `sensor.heating_short_cycles` utilise le compteur interne
  `telemetry.starts_last_hour`, jamais le read-back MQTT/HA de sa propre sortie.
- **Politique de métriques** : `HESTIA_CORRECTED_METRICS=true` additionne les
  `ref_kwh` quotidiens du mois et unifie la condensation à **54/60 °C** ;
  `false` conserve la formule mensuelle legacy et l'échelle brute commune
  **45/50/55 °C → 98/94/90/80 %** pour les deux capteurs de condensation.
  Le retrait de `seuil_alerte: 3` est inconditionnel.
- **Dégradation explicite** : une horloge invalide publie les 43 capteurs gaz
  à `unknown` et le boost ECS à `unavailable` au lieu de laisser un état
  retained obsolète. Les floats non finis deviennent `unknown`/`unavailable`
  (attributs dérivés omis) et sont refusés avant persistance JSON avec le nom
  du champ.

## 7. Règles transverses

- **Horloges locales** : tous les timers métier (`00:00`, `03:30`, `06:00`,
  `19:00`, `19h05`, `20h30`, `21h15`, `22h00`, `22h15`) sont calculés en
  **Europe/Paris** via `chrono-tz`, jamais en UTC fixe ni `+ 86 400 s`.
- **Entity IDs canoniques** : les capteurs republiés conservent les
  `entity_id` historiques pour garantir la compatibilité dashboards, Alexa,
  InfluxDB et `hermes-scripts/` (contrat détaillé dans
  [ha-contract.md](ha-contract.md)).
- **Entité ignorée** :
  `binary_sensor.vitrocrossal_300_cu3a_dhw_circulation_pump` est
  explicitement **blacklistée** du désérialiseur — aucun effet, aucun log
  thermique, même en cas de bascule sauvage on/off.
