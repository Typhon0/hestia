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
  En mode `full` avec modèle salon appris uniquement, le Lot 3 réduit ces
  planchers (chauffe **10 min** pour un arrêt par inertie seul, repos
  **20/15 min** + frein `< 2` démarrages de mode commandés/h) — détail
  verrouillé en §8 ; `shadow`/`schedule` gardent **15/45/25 min**.
- **Absences** (tiers) :
  - `< 2 h` : sortie courte, **pas de coupure** (inertie pierre de Jaumont) ;
  - `2–4 h` : salon **18 °C**, chambre éco **16 °C** ;
  - `≥ 4 h` : salon **16 °C**, chambre **14 °C**
    (`input_number.heating_chambre_away`, décision 14,0 °C) ;
  - absence **forcée** : salon 16 °C, chambre 14 °C, ECS coupée (10 °C) ;
    **auto-effacement au retour** (incident 01/01/2027 — maison restée bloquée
    en absence forcée **2 h 21 min** jusqu'à un reset manuel) : sur la
    transition observée `zone.home` **0 → >0** (`state.last_zone_home ==
    Some(0)` capturé **avant** sa mise à jour par `update_presence`, et compte
    courant `Valid` `> 0`), si `input_boolean.chauffage_mode_absence_forcee`
    est encore `Valid(true)`, `heating.rs` émet `SetHelper(ABSENCE_FORCED_ENTITY,
    Bool(false))` (domaine `heating`, **coût ViCare 0**, sans confirmation) ;
    l'évaluation de présence est **inchangée** — le tick du retour reste en
    tier `ForcedAway` (le snapshot lit encore `on`) et la maison sort de
    l'absence forcée au tick suivant, une fois le helper relu `off`. **Jamais
    d'effacement** si le helper a été activé manuellement **maison présente**
    (`previous_home` `None` — boot à froid — ou `Some(> 0)`), si le compte
    courant est `0` ou invalide (`Unavailable`/`Unknown`), ou si le helper
    n'est pas `Valid(true)` ;
  - **préchauffage** : fenêtre retour prévu **[-2 h, +3 h]**, déclenché 3 h
    avant le retour (`input_datetime.chauffage_retour_prevu`) ; en mode
    `schedule`/`full` (Lot 2), la borne haute devient le préchauffage
    adaptatif coordonné (voir §8).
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
- **Décision explicable (Lot 3)** : `HeatingDecision.reason: HeatingReason`
  calculé dans la **même passe** que `desired_mode` et `commands` (zéro
  dérive). Précedence verrouillée : `frost` > `sensors_lost` >
  `cooldown_blocked` (changement de mode souhaité et bloqué) >
  `preheating_return` > `away` (tier away et ne chauffe pas) >
  `demand_both`/`demand_salon`/`demand_chambre` > `inertia_stop` (mode
  `full` uniquement, inertie a coupé le salon sans demande chambre) >
  `optimal_stop` (arrêt anticipé actif, aucune demande) > `idle` >
  `unknown`. Publié sur `sensor.hestia_heating_decision` (état =
  `snake_case` stable, attribut `label` = libellé FR). `blocked_until_ms`
  = `since_ms + required_ms` exact quand le cooldown bloque, calculé par
  le même `CooldownStatus` qui conditionne la commande — affichage et
  actionnement ne peuvent pas diverger. Détail du capteur en
  [ha-contract.md](ha-contract.md) §5. **Garde `preheat_start` (Lot 5)** :
  l'attribut n'est publié que si `someone_home == Some(false)` **et**
  `now_ms <= return_expected_ms + PREHEAT_AFTER_MS` (grâce post-retour
  2 h) — jamais de vieille date maison présente ou retour périmé.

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
  - **Anti-yoyo (incident 29/12)** : l'urgence est un **verrou persistant**
    (`trv_puits_emergency_active` / `trv_puits_emergency_since_ms` dans
    `EngineState`, `#[serde(default)]`, zéro migration SQLite) — entrée à
    `starts_last_hour ≥ 5`, sortie uniquement à `starts_last_hour ≤ 3`
    **et** après un maintien minimal de **15 min** (`PUITS_MIN_HOLD_MS`,
    sûr au recul d'horloge : `now_ms < since` ou `since` absent compte
    comme maintien écoulé) ; toute inéligibilité (hors fenêtre
    **[08:00, 21:30)** Paris, absence, verrou, aération) **efface
    immédiatement** le verrou. Fini l'oscillation 5 ↔ 4 de la fenêtre
    glissante 60 min qui yoyoait le TRV 14 ↔ 25 °C en < 20 min.
  - **Limites fixes** (incident 30/12 : le plafond dynamique `cible + 1,5 °C`
    réduisait la surface de décharge et aggravait les cycles courts chaudière
    — 62 départs / 6,4 min en moyenne le 30/12 — il est reverté) : `open`
    = **19,0 °C**, `closed` = **18,5 °C** (hystérésis exacte **0,5 °C**),
    quelle que soit la cible. Vanne ouverte : ferme à `≥ 19,0 °C` ; vanne
    fermée : rouvre à `< 18,5 °C`.
  - **`large_delta` neutralisé** pendant le puits **et** sur le tick de
    sortie (`emergency_exited`) : ni l'ouverture ni la fermeture liée au
    puits ne court-circuitent l'anti-battement **20 min**. **Inchangés** :
    `frost`, `locked`, `aeration_active`, `lock_update.force_write` et
    `exercise_update.force_write` bypassent **toujours** l'anti-battement.
- **Sécurité radiateur bloqué** (incident 19–20/12, durci le 02/01/2027 —
  incident 01–02/01/2027 : 16/16 événements `valve-lock safety` étaient des
  **faux positifs**, éliminés par la condition `burner == on` et les seuils
  relevés ; gap anti-cycle-court maximal mesuré : **11,0 min OFF**) :
  - compteur `accumulated_hot_ms` = temps **effectif** chaudière chaude
    **et brûleur allumé** : incrémenté uniquement si `boiler_t ≥ 32 °C`
    **ET** `burner == on` (logique de Kleene à 3 valeurs : `Unavailable` /
    `Unknown` sur le brûleur **ou** la chaudière **met en pause** le compteur
    sans l'incrémenter ni le réinitialiser), pompe `on`, hors DHW,
    TRV ≥ **24 °C**, chambre et corps de chauffe froids
    (`< max(chb_t + 1,5 ; 18,0 °C)` — seuil corps froid **dynamique**) ;
  - **garde « démarrage à froid »** (incident 28/12 — faux `trv_valve_locked`
    à 09:39 sur une maison vide qui se réchauffait normalement, +5,3 °C en
    3 h 30) : la forme d'anomalie est **supprimée** (`&& !bedroom_is_rising`
    dans `anomaly_input`) tant que la chambre présente une hausse nette
    **≥ 0,4 °C** sur les **30 dernières minutes** (`ANOMALY_MIN_RISE_C` /
    `ANOMALY_RISE_WINDOW_MS`, avec tolérance IEEE-754 `ANOMALY_RISE_EPSILON_C`
    = 1e-9 : les vraies paires Aqara +0,4 °C comme 16,0 → 16,4 soustraient à
    0,3999999999999986 < 0,4_f64 — sans epsilon ~40 % des vraies hausses
    +0,4 °C seraient silencieusement rejetées), ancrée sur l'échantillon
    `chambre` valide le **plus ancien** de la fenêtre (un creux suivi d'un
    rebond vers la ligne de base ne réarme pas la suspicion) ; échantillons
    non finis, futurs ou plus vieux que la fenêtre ignorés (âge calculé par
    `checked_sub`) ;
    **sans échantillon valide dans la fenêtre** (démarrage à froid du daemon,
    historique vide), la garde est **inactive** (`false`) et le comportement
    de sécurité d'avant est **inchangé** — une chambre stable ou qui refroidit
    continue de verrouiller après 70 min effectives ;
  - une baisse transitoire `< 32 °C` **ou** un brûleur `off` **met en pause**
    le compteur **sans le réinitialiser** ; seul un retour `< 32 °C` **ou**
    brûleur `off` **continu ≥ 15 min** (`COLD_RESET_MS`, ou la fin de la
    demande de chauffe) le remet à zéro — immunité au clignotement de
    `boiler_t` et aux cycles courts brûleur ;
  - **auto-rattrapage non bloquant à 35 min effectives** (`RECOVERY_HOT_MS`
    = 2 100 000 ms, max **1×/h**) : état `AutoRecovering`, séquence
    **5 °C → 20 s → 25 °C** pilotée par `resume_at_ms` (**zéro `sleep`**
    dans la boucle) — fenêtre de **35 min** pour prouver que la chambre se
    réchauffe avant tout verrouillage ;
  - **verrouillage à 70 min effectives** (`LOCK_HOT_MS` = 4 200 000 ms,
    soit 35 min de plus que le seuil d'auto-rattrapage) : état `Locked`,
    appel chambre coupé, miroir `input_boolean.securite_vanne_chambre_bloquee`
    écrit pour le dashboard et le rollback ;
  - **réarmement bloqué en absence** (pas de réarmement temporisé sauvage) ;
    réarmement immédiat si corps > 18,0 °C / chambre > 16,5 °C / piles >
    30 % ; **rappel mobile au retour**.
  - > [!CAUTION]
    > **Mode `external` et détection de vanne bloquée** : le détecteur
    > (`anomaly_input` / `physical_rearm`) utilise
    > `climate.thermostat1.current_temperature` comme proxy du **corps de
    > chauffe**. Si, en mode `external`, le climate affiche la valeur
    > externe au lieu de la sonde interne, ce détecteur devient **aveugle**
    > (ou déclenche à tort). Ne pas activer `HESTIA_TRV_FORCE_EXTERNAL=true`
    > avant d'avoir exécuté le protocole de test manuel
    > (docs/operations.md) et validé le Lot 5 (détection v2) si le climate
    > suit la valeur externe.
- **Surveillance matériel** : piles **< 2 350 mV**, défaut de calibration
  (délai 15 min), alarme de vanne ; anti-répétition d'alerte 24 h.
- **Sync sonde externe** (`number.thermostat1_external_temperature_input`,
  entier **0..55**) : la valeur observée de l'input **prime** sur l'état
  persisté `trv_last_external_value` (qui ne sert plus que de miroir de
  diagnostic) :

  | Entrée observée | Écriture ? |
  | --- | --- |
  | `Unavailable`, `ParseError`, `Valid` non fini | **non** (conservateur) |
  | `Unknown` / `NullAttribute` | **oui** (cooldown 15 min) — corrige le bug « on croit avoir écrit 18 » |
  | `Valid(v)` | oui si `round(T) ≠ round(v)` **et** `\|T − v\| ≥ 0,7 °C` (cooldown 15 min) |
  | `Valid(v)` + rafraîchissement dû | **oui même inchangé** |

  - **Précondition select** : écriture si le select observé est `external`
    (comportement historique), **ou** en phase d'**amorçage** —
    `HESTIA_TRV_FORCE_EXTERNAL=true`, select observé `internal` et chambre
    valide **en continu ≥ 10 min**. Select observé `Unknown` → aucune
    écriture (jamais d'écriture aveugle). Jamais d'écriture si la température
    chambre n'est pas finie.
  - **Rafraîchissement** (`HESTIA_TRV_EXTERNAL_REFRESH_MIN`, défaut **30**,
    `0` = désactivé) : réécriture périodique même inchangée, uniquement si
    select observé `external` + chambre valide + `now − dernier_sync ≥`
    refresh_min (ou jamais synchronisé). Le cooldown **15 min** s'applique
    aussi aux rafraîchissements : une valeur `< 15` est efficacement **15**.
  - Hystérésis **±0,7 °C** autour de la valeur **observée** + cooldown
    **15 min** (anti-drain des piles Aqara E1 autour de 18,49 ↔ 18,51 °C).
- **Gestionnaire de sonde TRV** (`trv_sensor_mgr`, actif seulement si
  `HESTIA_TRV_FORCE_EXTERNAL=true` ; sinon zéro commande select, zéro alerte,
  état intact) :
  - **Amorçage puis bascule** : chambre valide en continu **≥ 10 min** →
    la valeur externe est écrite **même si le select est encore `internal`** ;
    puis, une fois l'input observé `Valid(v)` avec
    `\|v − round(chambre)\| < 1,0 °C` (le TRV a notre valeur) et le cooldown
    select écoulé, commande `SetTrvSensor(External)`
    (`select.select_option` sur `select.thermostat1_sensor`).
  - **Repli** : chambre invalide en continu **≥ 30 min** alors que le select
    est observé `external` → `SetTrvSensor(Internal)` + alerte
    **`trv_sensor_fallback_internal`** (`Warning`, anti-spam **24 h**,
    tolérant aux reculs d'horloge, horodatée à la proposition).
  - **Retour sur `external`** dès que la chambre est valide **en continu
    ≥ 10 min** (même chemin que l'amorçage, y compris après un repli).
  - **≥ 30 min entre deux écritures de select**, dans les deux sens
    (anti-battement) ; un recul d'horloge bloque prudemment l'écriture.
  - **Bascule manuelle** d'un utilisateur vers `internal` alors que le flag
    est actif et la chambre saine : **re-corrigée** par le chemin
    Amorçage→External après le cooldown (comportement documenté, comme
    `window_detection`).
  - Select observé `Unknown`/`Unavailable` : aucune commande select (pas
    d'écriture aveugle), trackers de validité mis à jour quand même.
  - L'état observé du select est la **source de vérité** ; `fallback_active`
    n'est qu'un drapeau de diagnostic posé à la proposition.
- **Exercice hebdomadaire de vanne** (`trv_exercise`, Lot 4, actif seulement
  si `HESTIA_TRV_EXERCISE_ENABLED=true`, défaut **false**) — évite le
  grippage de la vanne pendant les longs arrêts estivaux :
  - **Séquence non bloquante** (même patron `resume_at_ms` que
    l'auto-rattrapage, **zéro `sleep`**) : `5 °C` (`Closing`, **20 s**) →
    `25 °C` (`Opening`, **60 s**) → **retour à la cible normale** ;
    `last_done_ms` n'est enregistré qu'à la fin du `Opening`.
  - **Déclencheur** (toutes conditions requises) : dimanche **12 h–20 h**
    Europe/Paris (fenêtre `[12, 20)` — reportée à chaque tick tant que la
    fenêtre est ouverte, **sautée pour la semaine** après 20 h), **≥ 7 jours**
    depuis le dernier exercice terminé (ou jamais fait), `valve_lock ==
    Normal` **et** pas de verrou sécurité observé, **pas de gel**
    (aucune pièce `< 8 °C`), pas d'aération chambre, chauffage **inactif**
    (`heating_active == Some(false)`) **et aucune demande de chauffe
    chambre** (bit persisté ou chambre `<` consigne), lectures TRV valides,
    et **anti-battement 20 min respecté** avant le démarrage.
  - **Pendant la séquence**, les pas de 20 s / 60 s **bypassent
    l'anti-battement** (sinon la séquence ne pourrait jamais se terminer) ;
    le retour à la cible normale **bypasse** aussi l'anti-battement laissé
    par les écritures de l'exercice.
  - **Interruption immédiate** (retour à `Idle`, **sans** `last_done_ms` —
    réessayable dans la fenêtre ou la semaine suivante) si une condition de
    sûreté/priorité casse : flag désactivé, gel, `valve_lock != Normal` ou
    verrou sécurité observé, `heating_active != Some(false)`, demande de
    chauffe chambre, aération chambre, lectures TRV invalides. Le contrôle
    normal reprend immédiatement la main.
  - **Redémarrage** en cours de séquence : l'état persisté (`Closing` /
    `Opening` + `resume_at_ms`) dans `kv_state` reprise proprement
    (`#[serde(default)]`, entiers/enums uniquement, **aucune migration
    SQLite**).
  - Écritures **Zigbee locales** (`ControlDomain::Trv`, `vicare_cost = 0`,
    `Confirmation::TrvTarget`) — **muettes en shadow** (le domaine `trv`
    n'est pas activé) ; pendant l'exercice, la fenêtre d'apprentissage
    thermique **chambre** est marquée `disturbed` (§8).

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
- **`SetDhwTarget` exige une lecture finie de la cible observée** :
  `number.vitrocrossal_300_cu3a_dhw_temperature` (`snapshot.dhw_target`) doit
  être `Valid` **et finie**, sinon aucune écriture n'est émise — aligné sur
  le chauffage / TRV / courbe. Une entité ViCare `unavailable` ne brûle plus
  le quota d'écritures quotidien à chaque expiration du TTL `in_flight`
  (incident 29/12) ; la cible désirée (`ecs.target_c`, sujet shadow
  `ecs_target`) et les états internes (horaire, boost, légionelle) restent
  calculés normalement, et la première lecture finie revenue applique la
  consigne attendue au tick suivant.

## 5. Aération (`aeration.rs`)

- **Fenêtre glissante de 360 s ancrée** au dernier échantillon
  `≤ now − 360 s` (+ tous les échantillons suivants) : finit les faux
  négatifs après une période stable avant l'ouverture de la fenêtre.
  **Sans ancre, pas de gradient** (minimum 3 échantillons).
- **Ancre périmée = absente** : une ancre plus vieille que
  **360 s + 15 min** (`ANCHOR_MAX_AGE_MS`) par rapport à `now` est traitée
  comme absente — pas de fenêtre, pas de gradient, `sample_count = 0`
  (même règle « pas d'ancre, pas de gradient » qu'au boot). Après une
  longue coupure de données, un échantillon d'avant-coupure ne doit pas
  être intégré à un gradient contre des échantillons frais.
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
- **Fermeture sur trou aveugle** (`OBSERVATION_GAP_CLOSE_MS` = **10 min**) :
  dès qu'aucun niveau `Valid` n'a été observé depuis **> 10 min** (coupure de
  courant, daemon arrêté, ViCare `unavailable`), tout intervalle ouvert
  `burner` / `dhw_charging` est fermé à la **dernière observation valide**
  (`last_*_valid_ts_ms`, jamais au temps de reprise) et le niveau repasse à
  `None` ; la lecture courante est ensuite traitée normalement (adoptée sans
  démarrer d'intervalle fantôme ni de durée rétroactive). Un vrai cycle long
  (lectures `Valid` au moins toutes les minutes) n'est **jamais** coupé ; un
  redémarrage court (< 10 min, borne exacte exclue) conserve la continuité.
  Horloge arrière : ni fermeture ni écrasement de `last_*_valid_ts_ms`.
  La ligne SQLite est fermée au **même timestamp exact** par
  `sync_interval_store` (y compris quand la lecture courante est invalide).
- **Réparation automatique au démarrage** (`OUTAGE_REPAIR_MIN_DURATION_MS` =
  **60 min**) : au boot, tout intervalle retained (aujourd'hui/hier Paris)
  de **> 60 min** contenant un trou **> 10 min** dans l'union des
  `temp_samples` (`salon` + `chambre` + `outside`) est tronqué au dernier
  sample avant le trou, **en mémoire et dans SQLite**, puis persisté
  immédiatement. Idempotent (2ᵉ run = no-op strict) ; un cycle continu avec
  samples réguliers n'est jamais touché. Corrige rétroactivement le
  `daily_energy` du jour concerné dès la première évaluation.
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
- **Confirmation `in_flight` mono-entité (incident 29/12 — doubles
  écritures ViCare 17/17 paires)** : `SetVicareHeatingTarget` n'est
  confirmée que par **`climate.vitrocrossal_300_cu3a_heating`** (seule
  entité lue par le décodeur pour `snapshot.vicare_temperature`, attribut
  `temperature`) et `SetDhwTarget` que par
  **`number.vitrocrossal_300_cu3a_dhw_temperature`** (lue pour
  `snapshot.dhw_target`) — l'echo `state_changed` de l'entité écrite sœur
  (`number...normal_temperature`,
  `water_heater...domestic_hot_water`) ne libère **plus** `in_flight` :
  fini la double écriture à +21..+85 s pendant que l'attribut climatiseur
  accuse encore du retard (détail des services en
  [ha-contract.md](ha-contract.md) §3).

## 8. Modèle thermique auto-appris & suivi du préchauffage (`thermal.rs`)

Lot 1 — **shadow pur** : apprentissage, simulations, suivi du préchauffage et
capteurs MQTT uniquement. Lot 2 (`schedule` et `full`) : préchauffage
adaptatif coordonné + arrêt anticipé. Lot 3 (`full` uniquement) : régulation
par inertie dans la bande d'hystérésis. Le mode est choisi par
`HESTIA_THERMAL_CONTROL_MODE` (défaut `shadow`).

- **Modèle** : `dT/dt = (h − c·T_ext)·q − k·(T − T_ext) + s·S`,
  `dq/dt = (u − q)/τ` (`τ` si `u ≥ q`, `τ_off` sinon). Régression **4×4 WLS
  en ligne** (sommes d'équations normales uniquement, **aucun buffer de
  fenêtres**), ridge `0,01` + prior `h = 1,0 °C/h`, élimination de Gauss 4×4
  à pivot partiel.
- **22 candidats τ** par pièce : grille `0, 10, 20, 30, 45, 60, 90, 120, 180,
  240, 300, 360, 480, 720 min` + 8 paires asymétriques `(10,30) (10,60)
  (15,45) (20,60) (30,90) (60,180) (120,360) (180,540)`. Sélection sur
  **MAE plafonnée à 1,0 °C/h, sans poids Huber** (`select_err`/`select_w`) —
  un mauvais τ ne peut pas masquer ses erreurs de transition.
- **Fenêtres de 30 min**, trou `> 20 min` = fenêtre perturbée (détecté aussi
  après reboot via `last_obs_ts_ms` persisté). Garde-fou `τ ≤ 0` : `q`
  suit `u` instantanément `(u, u)`, jamais de division par zéro.
- **Oubli 14 j par fenêtre valide ingérée uniquement** (`FORGET =
  0,5^(1/672)` appliqué dans `ThermalFit::add`) — **jamais sur le temps
  calendaire** : 10 jours de vacances ou de perturbations n'effacent ni le
  modèle ni les compteurs. `learned` = `heat_windows ≥ 8` **et**
  `idle_windows ≥ 8` (compteurs décroissants, `q_mean ≥ 0,5` /
  `≤ 0,2`).
- **Robustesse Huber** : limite `2,5 °C/h`, active après **10 fenêtres** ;
  n'influence que la régression, jamais le classement des τ.
- **Garde-fous de solve** : `h > 0` et tout fini ; `k` abandonné si `< 0` ;
  `c` abandonné si spread extérieur `< 1,0 °C` ou `h − c·T ≤ 0` sur
  `T ∈ {−20, 20}` ; `s` abandonné si `a44 < 1,0`, `s ≤ 0` ou
  `s < 5·√(variance)` (test t).
- **Signal de chauffe `u(t)`** :
  - salon : `heating_active && !dhw_charging` ;
  - chambre : idem **+** `valve_lock == Normal` **+** logique TRV
    (`trv_temp < 24 °C` ou state `off` → `u = 0` ; appelant avec mesure
    `< trv_temp − 0,5` → `u = 1` si chaudière en chauffe ; sinon modulation
    proportionnelle partielle Aqara E1 → **perturbé**).
- **Perturbations** (fenêtre jetée, `q` ré-ancré sur la commande courante) :
  aération active, `dhw_charging`, lectures invalides, `u` inconnu, trou
  `> 20 min`, pas d'horloge arrière intégré, `valve_lock != Normal`,
  **exercice hebdomadaire de vanne actif** (Lot 4 : `trv_exercise.phase !=
  Idle` — pendant les pas 5 °C / 25 °C le TRV n'est pas piloté par la
  demande de chauffe, la fenêtre chambre est jetée pour ne pas polluer
  `u_chambre`), **coupure météo de jour** si `HESTIA_WEATHER_ENTITY`
  configurée
  (`sun_elevation > 0` + météo invalide) ; la nuit (`elevation ≤ 0`),
  `S = 0` est valide et non perturbé ; météo **non configurée** → `S = 0`
  sans perturbation (`a44 < SUN_MIN` donc `s = 0`).
- **Solaire** : `S = max(0, sin(elevation)) · (1 − 0,75·cover^3,4)` ;
  `cover` depuis `cloud_coverage` — **toujours un pourcentage HA `0..=100`
  divisé par 100** (`cover_fraction` : `1,0` = 1 % de nuage = ciel quasi
  dégagé, **pas** 100 % couvert ; valeurs bornées `[0,1]`) — ou table de
  conditions (`sunny 0,1`, `partlycloudy 0,5`, `cloudy 0,9`, pluie/neige/
  brouillard `1,0`…) ; `sun.sun` attr `elevation` ; NOAA optionnel via
  `HESTIA_LATITUDE`/`HESTIA_LONGITUDE` pour les simulations futures ;
  prévisions `weather.get_forecasts` horaires rafraîchies toutes **30 min**
  (enveloppe `result.response[entity].forecast`, 24 points max, cache expiré
  après 90 min). Les couvertures restent en pourcentages bruts dans les
  fermetures de simulation pour n'être normalisées **qu'une seule fois**.
- **Préchauffage** : `recommended = clamp(ceil(simulé) + 15 min, 30, 360)`,
  repli fixe **180 min** tant que non appris ; `PreheatTracker` **séparé
  salon/chambre** + `trigger_room` (`salon|chambre|both`, pièce dont le
  préchauffage adaptatif est le plus long) ; un démarrage piloté par la
  chambre n'alimente pas les statistiques salon ; historique borné à
  **20 résultats** ; interruption **avant** `return_expected_ms` non
  enregistrée ; `offset_min = (reached − return)/60 000` (négatif = avance).
- **Lot 2 — préchauffage adaptatif coordonné** (modes `schedule`/`full`
  uniquement ; `shadow` garde la fenêtre fixe 3 h et ne touche à aucun
  verrou) :
  - plan pré-calculé avant `heating::evaluate` (`thermal::build_context`) :
    `salon_preheat_ms` simulé vers la cible de confort (repli 3 h si non
    appris), `chambre_preheat_ms` simulé si chambre apprise (sinon `None`) ;
    chaudière à **`max(salon, chambre)` borné `[30 min ; 6 h]`** (marge
    +15 min déjà incluse) ;
  - `trigger_room` : `both` si écart salon/chambre **≤ 1 min**, `chambre`
    si la chambre est plus longue, sinon `salon` (`both` en repli sans
    modèle appris) ;
  - **verrouillage anti-battement** (`preheat_latched_return_ms`) : une fois
    `PreheatingReturn` entré pour un `return_expected_ms`, l'épisode reste
    verrouillé malgré les fluctuations de l'estimation (±30 min), jusqu'au
    retour réel, à un changement d'horaire prévu, ou au dépassement de
    **+2 h** après le retour — ces conditions effacent aussi le verrou TRV ;
  - **ouverture TRV chambre différée** (`preheat_trv_latched_return_ms`) :
    pendant `PreheatingReturn`, si chambre apprise, la cible chambre reste
    à la valeur absence (`heating_chambre_away`) tant que
    `now < retour − preheat_chambre`, puis cible normale et verrou posé ;
    chambre non apprise → cible normale immédiatement ;
  - les cibles d'épisode du tracker viennent du contexte (cibles de
    confort), jamais de la cible absence tenue pendant le différé.
- **Lot 2 — arrêt anticipé (optimal stop)** (modes `schedule`/`full`,
  tier `Present`, modèle appris) :
  - salon : bascule **21h30 Europe/Paris** (transition `hour >= 21.5` de
    `normal_targets`), cible réduite `heating_salon_night` ; chambre :
    uniquement si `HESTIA_CHAMBRE_STOP_TIME` est configuré, cible réduite
    `heating_chambre_eco` ;
  - fenêtre **(0 ; 60 min]** avant la bascule ; plancher de confort =
    **`cible_courante − 0,4 °C`** (hystérésis), **jamais** la cible
    suivante ; engagement si `predict_cooling_minutes` n'atteint pas le
    plancher avant la bascule (ou jamais sous 60 min) ;
  - **annulation de sécurité persistée** : si `T_pièce < plancher` et
    `remaining >= 15 min` (`MINIMUM_HEAT_MS`), retour à la cible confort et
    `*_optimal_stop_cancelled_until_ms = stop_ts` (interdit toute
    ré-engagement jusqu'à la bascule, effacé après) ; si
    `remaining < 15 min`, **pas d'annulation** (pas de micro-relance avant
    le coucher) ;
  - la coupure chaudière passe toujours par `mode_cooldown_allows` :
    **`MINIMUM_HEAT_MS` (15 min)** et les cooldowns restent autoritaires ;
  - hors-gel `< 8 °C`, repli sondes perdues `17 °C`, verrouillage vanne et
    aération restent **strictement prioritaires** sur tout le Lot 2 ;
  - `salon_optimal_stop_active` / `chambre_optimal_stop_active` publiés sur
    `sensor.hestia_preheat_estimate` (`false` en mode `shadow`).
- **Compteur de démarrages commandés (Lot 3)** :
  `heating_mode_start_times_ms` enregistre `now_ms` dans
  `EngineState::confirm` **uniquement** sur transition commandée
  non-chauffe → chauffe (`Confirmation::VicareMode(new_mode)` avec
  `last_vicare_mode` précédent `Some` non chauffant) — **jamais** sur
  `None → valide` au boot ou à une reconnexion HA ; purge des timestamps
  `> 60 min` ; helper `heating_mode_starts_last_hour(now_ms)` (frein
  anti-court-cycle Lot 3, distinct du compteur brûleur brut
  `telemetry.starts_last_hour`).
- **Lot 3 — régulation par inertie** (mode `full` uniquement pour
  l'actionnement ; la décision est calculée et publiée dans **tous** les
  modes) :
  - **Helper pur unique** `thermal::inertia_decision` (entrée
    `InertiaInput`) : calculé **une seule fois** par passe dans
    `heating::evaluate_with_thermal`, porté par
    `HeatingDecision.inertia_decision` et republié **à l'identique** par
    `thermal::evaluate` sur `sensor.hestia_preheat_estimate`
    (`inertia_shadow_decision`) — publication shadow et actionnement `full`
    ne peuvent jamais diverger. Valeurs verrouillées :
    `none | stop | start | inertia_blocked_short_cycle | not_learned |
    outside_band`.
  - **Bande** (salon uniquement) : `salon_temp` et cible valides/finies,
    hors-gel (`>= 8,0 °C`), pas d'aération salon, pas de sondes perdues,
    et température **strictement dans `[cible − 0,4 ; cible)`** — la bande
    où `room_demand` conserve la demande précédente. Hors bande (ou gel /
    aération / sondes perdues) → `outside_band` ; lectures invalides →
    `none` ; modèle non appris ou non résolu → `not_learned`.
  - **Arrêt anticipé** (demande salon précédente active) : horizon
    `min(2·τ_off, 60 min)` (`INERTIA_STOP_HORIZON_MAX_MIN` — radiateurs,
    dépassement réel observé médiane **0,2 °C**, max **0,2 °C** ; jamais
    `2·540 = 1080 min`), `peak = extreme_ahead(T, u=0, outdoor_fn, sun_fn)`
    avec météo **dynamique** (prévisions horaires + NOAA, jamais un soleil
    de midi figé) ; si `peak >= cible` → `stop`.
  - **Démarrage anticipé** (demande salon précédente inactive) : horizon
    `min(2·τ, 90 min)` (`INERTIA_START_HORIZON_MAX_MIN`), `trough =
    extreme_ahead(T, u=1, ...)` ; si `trough <= cible − 0,4` → frein
    anti-court-cycle dur : `heating_mode_starts_last_hour(now) < 2`
    (`INERTIA_MAX_MODE_STARTS_PER_HOUR`, compteur de démarrages de mode
    **commandés** — jamais `telemetry.starts_last_hour`, médiane brûleur
    **7/h** dans `hestia-shadow.db`) ; si ouvert → `start`, sinon →
    `inertia_blocked_short_cycle` (demande maintenue à false + log
    `tracing::warn!` structuré en mode `full`).
  - **Découplage strict salon/chambre** : en `full`, un `stop` ne met à
    false **que** `demands.salon` (raison de commande
    `inertia anticipation stop`) — une demande chambre légitime
    (`demands.bedroom == true`) conserve `desired_mode = ForcedNormal`.
  - **Planchers réduits** (`mode_cooldown_allows`, uniquement si
    `mode == Full` **et** modèle salon appris+résolu **et** `!away` **et**
    transition hors gel / sondes perdues / grâce ECS forcée) :
    chauffe min **10 min** (`INERTIA_MIN_HEAT_MS`, vs 15) **uniquement**
    pour un arrêt par inertie — les coupures *optimal stop* (Lot 2) et
    standard gardent **15 min** (`MINIMUM_HEAT_MS`) ; repos avant
    démarrage **20 min jour** (`INERTIA_DAY_OFF_COOLDOWN_MS`, vs 45) /
    **15 min nuit** (`INERTIA_NIGHT_OFF_COOLDOWN_MS`, vs 25), avec
    enforce du frein `heating_mode_starts_last_hour < 2` sur tout
    démarrage en plancher réduit. En `shadow` et `schedule`, tous les
    cooldowns restent strictement **15 / 45 / 25 min** et `demands.salon`
    n'est jamais modifié.
  - **Sûreté inchangée** : hors-gel `< 8,0 °C`, repli sondes perdues
    `17 °C`, verrouillage vanne, cooldowns d'absence et grâce ECS forcée
    restent **strictement prioritaires** sur toute décision d'inertie.
- **Lot 5 — diagnostics `outdoor_spread` / `sun_seen`** (publiés sur
  `sensor.hestia_{salon,chambre}_thermal_model` et dans
  `hestiad report-thermal`) : `outdoor_spread_c` = spread `max − min`
  observé (garde de rétention de `c` **inchangée**) ;
  `outdoor_spread_q2_c` = écart-type pondéré `q²` de `T_ext` pendant la
  chauffe, dérivé des équations normales du fit sélectionné (fit 0 si
  aucun) : `sqrt(a22/a11 − (a12/a11)²)` borné à `≥ 0`, **omis** si
  `a11 ≤ 0` (NaN inclus) ou non fini ; `sun_seen` = `a44` du fit
  sélectionné. Seuils de comparaison publiés à côté :
  `curve_min_spread_c = 1,0` et `sun_min = 1,0`. Tout attribut optionnel
  non fini est **omis** (jamais `NaN`/`inf`/`null`).
- **Lot 5 — alerte « chauffe sans effet » (`no_effect`)** (active **même
  en `shadow`**, zéro commande) : surveillance par pièce tant que
  `HESTIA_NO_EFFECT_HOURS > 0` (défaut **2 h**, `0` = désactivé), modèle
  **appris et résolu**, observation **propre** avec `u == 1,0` (exclut de
  fait aération, ECS, verrou vanne, exercice TRV, modulation partielle TRV,
  coupure météo de jour), hors-gel (`≥ 8,0 °C`), cible valide, et
  `T_pièce < cible − 0,5 °C` (**− 0,3 °C** si la surveillance est déjà en
  cours — hystérésis). Toute interruption **efface la session** (mais
  conserve `last_alert_ms` pour l'anti-spam). Trou `> 20 min` ou horloge
  arrière → **reset de session** sans faux déclenchement. Accumulation de
  `T_ext` **pondérée par le temps** (`outdoor_sum`/`outdoor_weight` en
  heures). Dès `elapsed ≥ no_effect_hours` et `!alerted` :
  `expected_rise = simulate_temp(start_T, T_ext_moyen, q_start, u=1,
  elapsed_min) − start_T` (même intégration Euler 1 min que
  `predict_minutes`, helper `ThermalModel::simulate_temp` partagé) ;
  alerte `Warning` `thermal_no_effect_salon` / `thermal_no_effect_chambre`
  si `expected_rise ≥ 0,3 °C` **et** `actual_rise < expected_rise / 3`.
  Anti-spam **24 h** sûr au recul NTP (`last_alert_ms` dans le futur ou
  `elapsed ≥ 24 h` → ré-alerte autorisée). Routage
  `alert_domain()` explicite : `thermal_no_effect_salon` → `Heating`,
  `thermal_no_effect_chambre` → `Trv` (sans cette entrée, le préfixe
  `thermal_` non mappé laisserait l'alerte en shadow permanent).
  **Suffixe contextuel (incident 29/12)** : si le verrou d'urgence du
  puits chambre est engagé (`state.trv_puits_emergency_active`, déjà à
  jour car la passe TRV précède la passe thermique dans
  `engine::evaluate`), le message de `thermal_no_effect_salon` est
  suffixé de ` (délestage puits chambre actif)` — **aucun changement de
  seuil ni de déclenchement**, et **jamais** pour
  `thermal_no_effect_chambre`.
- **Lot 5 — reset thermique** : helper partagé
  `ThermalState::reset_room(ThermalRoom::{Salon,Chambre})` (learner +
  `no_effect` + tracker de la pièce, rien d'autre) utilisé par **deux**
  chemins : CLI `hestiad reset-thermal <salon|chambre|all>` (verrouillée
  par `InstanceLock` — échec rapide si le démon tourne) et événements UI
  `reset_thermal_salon` / `reset_thermal_chambre` (HA `hestia_command` /
  MQTT `hestia/cmd/#`, `retained` rejetés), consommés dans
  `engine::evaluate` **avant** `thermal::build_context` pour que le même
  tick voie l'état propre.
- **Extraction `temp_samples`** : `#[serde(skip)]` dans `EngineState`
  (kv_state allégé), hydratation SQLite au boot via
  `temp_samples_since_with_anchor` (outside **26 h**, chambre/salon **2 h**,
  + 1 ancre `≤ cutoff`) ; rétention `aeration::prune_samples` alignée ;
  aucun `dirty_temp_samples` parasite au premier tick.
- **CLI** : `hestiad report-thermal` (modèles persistés + trackers +
  diagnostics Lot 5) et `hestiad report-thermal --replay` (proxy hors-ligne :
  fusion des intervalles brûleur séparés de `≤ 8 min`, hors ECS ; labelled
  approximation) ; `hestiad reset-thermal <salon|chambre|all>` (Lot 5,
  verrou `InstanceLock`, réinitialise l'état thermique persisté de la ou
  des pièces ciblées).

## 9. Risque de moisissure DIN 4108-2 (`mold.rs`)

Surveillance **shadow pure** du point froid des murs pierre (chambre,
salon) selon DIN 4108-2 / EN ISO 13788, port de `mold.py` de
Smart-Heating-Control. **Zéro commande** chaudière/TRV, zéro migration
SQLite, zéro dépendance Cargo.

- **Modèle physique** (Magnus `17,62 / 243,12`) :
  `T_mur = min(T_pièce, T_ext + f_Rsi·(T_pièce − T_ext))` (jamais plus
  chaud que la pièce → en été `T_mur = T_pièce` et `RH_mur = RH_pièce`) ;
  `p_sat(T) = 6,112·exp(17,62·T/(243,12+T))` ;
  `RH_mur = clamp(RH_pièce·p_sat(T_pièce)/p_sat(T_mur), 0, 100)`.
  Référence verrouillée par tests : `T_pièce=16 °C, RH=65 %, T_ext=0 °C` →
  `T_rosee=9,4195 °C` ; `f=0,70` → `11,20 °C / 88,8021 %` ;
  `f=0,65` → `10,40 °C / 93,6498 %` ; `f=0,62` → `9,92 °C / 96,7002 %`.
  Toute entrée non finie, `RH` hors `[0,100]`, `f_Rsi` hors `(0,1]` ou
  `T ≤ −243,12 °C` → `None` (jamais de panic, jamais de `NaN` publié).
- **Activation** : `RH_mur ≥ 80 %` **continu pendant 60 min**
  (`MOLD_DELAY_MS`) → `active = true` + alerte `Severity::Warning`
  `mold_risk_chambre` / `mold_risk_salon` sur le front montant uniquement.
- **Acquittement** : `RH_mur < 75 %` → `active = false`. Bande
  d'hystérésis `75..80 %` : si `active`, reste actif ; sinon
  `above_since_ms = None` (le timer exige 60 min continues `≥ 80 %`).
- **Continuité des lectures** : si `last_valid_ts_ms` est absent, si
  l'horloge recule (`now < prev`) ou si le trou dépasse **20 min**
  (`MOLD_MAX_GAP_MS`), `above_since_ms = None` — une coupure de 55 min
  suivie d'un retour à 80,5 % ne déclenche **jamais** d'alerte instantanée.
  En revanche `active` n'est **jamais** modifié par une lecture invalide :
  une perte Zigbee temporaire ne masque pas une alerte déjà active.
- **Anti-spam 24 h** (`MOLD_ALERT_COOLDOWN_MS`) sur `last_alert_ms` ;
  un **recul d'horloge** (`now < last_alert_ms`) compte comme cooldown
  écoulé (une correction NTP ne doit jamais réduire les alertes au silence).
- **Sonde morte jamais rassurante** : lecture absente/invalide →
  `sensor.hestia_<pièce>_surface_humidity` publie **`None`** (payload
  `PAYLOAD_NONE` de HA → état `unknown` ; attributs manquants ou non finis
  **ommis**, jamais `null`/`NaN`). Le
  `binary_sensor.hestia_<pièce>_mold_risk` publie aussi `None` tant que
  `last_valid_ts_ms` est absent ou en perte > 20 min avec `!active` —
  **jamais `off`** ; si `active`, il publie `on` même pendant la coupure.
  Le littéral `unknown` n'est publié sur aucun des deux : HA le rejette sur
  un `binary_sensor` (« No matching payload found », état périmé conservé)
  et lève `ValueError` sur un capteur numérique avec unité/device_class/
  state_class.
- **Configuration** : `HESTIA_CHAMBRE_HUMIDITY_ENTITY` /
  `HESTIA_SALON_HUMIDITY_ENTITY` — **absente = activée** avec le défaut
  (`sensor.thermo_1_humidity` / `sensor.thermo_2_humidity`), **vide `""` =
  pièce désactivée** (aucun capteur, aucune alerte, aucune entité MQTT
  Discovery enregistrée) ; `HESTIA_MOLD_F_RSI` (défaut `0,65`, fini dans
  `(0,1]`) avec surcharges par pièce `HESTIA_CHAMBRE_MOLD_F_RSI` /
  `HESTIA_SALON_MOLD_F_RSI` (repli sur la valeur globale).
- **Entrées** : `WorldSnapshot.bedroom_humidity` / `salon_humidity`
  décodées **uniquement** depuis les entity_ids configurés (jamais
  hardcodés dans `is_input_entity`) ; le filtre WS `state_changed` et le
  resync initial les acceptent **dynamiquement**.
- **État persisté** : `EngineState.mold` (`MoldState` → `RoomMoldState`
  par pièce : `above_since_ms`, `last_valid_ts_ms`, `active`,
  `last_alert_ms`) — aucun `f64` stocké, rétrocompatible avec les
  `kv_state` legacy (champ absent → défaut).
