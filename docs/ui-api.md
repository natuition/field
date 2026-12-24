# API de l'interface du robot (v1)

La page du téléphone et le robot ne se parlent que par cette API. La machine à états et `main.py` ne changent pas.

```
Téléphone : uiWebRobot/ui/  ── HTTP + Socket.IO ──  uiWebRobot/ui_api/  ──  machine à états existante
                                                              └──────────  uiWebRobot/simulator/ (sans robot)
```

L'ancienne page reste sur `/`, inchangée. La nouvelle est sur `/ui/`.

## Règles

- HTTP sous `/api/v1`, en JSON. Aucune action par GET.
- Une écriture demande `Content-Type: application/json` (sinon 415), sauf le stop, toujours accepté.
- Une commande longue répond 202 tout de suite ; la suite se lit dans l'état.
- Une seule commande à la fois : sinon 409 `busy`. Le stop n'est jamais refusé : il attend son tour.
- Erreur : `{"error": {"code": "...", "message": "..."}}`.
- Une panne de l'API répond 500 `internal` et ne met pas le robot en erreur.

| Code | Cas |
|---|---|
| 400 | `bad_json`, `bad_length`, `bad_name`, `bad_value`, `bad_setting`, `unknown_strategy` |
| 404 | `unknown_field`, `unknown_language` |
| 409 | `busy`, `wrong_state`, `no_field` |
| 422 | `zone_refused` (zone trop petite) |

## HTTP

| Méthode et chemin | Corps | Réponse |
|---|---|---|
| `GET /state` | | état complet, voir plus bas |
| `GET /languages`, `/languages/<langue>` | | langues, textes |
| `GET /fields` | | `{current, fields}` |
| `PUT /fields/current` | `{name}` | comme `GET /fields` |
| `DELETE /fields?name=` | | comme `GET /fields` |
| `POST /fields/draft` | `{length}` | 202 : **le robot avance** jusqu'au stop |
| `PATCH /fields/draft` | `{length}` | `{length}` |
| `POST /fields/draft/validate` | `{length, name}` | 201 `{name}` |
| `GET /track` | | `{track, previous, instructions}` |
| `GET /settings`, `PATCH /settings` | `{id: valeur}` | réglages par groupe |
| `PUT /wheels` | `{released}` | `{released}` |
| `POST /checklist/validate` | `{strategy}` | 202 |
| `POST /commands/start`, `continue`, `demo-resume` | `{}` | 202 |
| `POST /commands/stop` | `{id}` facultatif | 202 `{status}` |
| `POST /system/restart-app` | `{}` | 202 |

`status` du stop : `accepted`, `already_stopping`, `halted` (roues arrêtées pendant la manœuvre de création de zone),
`duplicate` (même `id` déjà reçu), `not_running`.

### État

| Champ | Contenu |
|---|---|
| `api`, `serial_number`, `language` | version, robot, langue |
| `state` | `check`, `wait_working`, `create_field`, `starting`, `resume`, `working`, `physical_blocage`, `calibrate`, `actuator_screening`, `error` |
| `controls` | boutons, joystick, curseur, blocage : le JSON de `FrontEndObjects`, ou `null` |
| `checklist` | `{strategies, prechecked}` en `check` |
| `error` | `{reason}` en `error` |
| `settings_available`, `config` | réglages ouverts ou non ; `{demo_mode, slider}` |
| `busy` | commande en cours, ou `null` |
| `work_ready` | `main.py` a annoncé le début du travail |
| `telemetry` | `voltage {status: ok, bumper, resetting ou unknown ; value ; source}`, `gps {quality, age}` |
| `camera_url` | seulement par HTTP |

## Socket.IO, espace `/api/v1`

| Sens | Événements |
|---|---|
| page → robot | `joystick {x, y, seq}` (-100 à 100 ; un `seq` en retard est ignoré), `stop {id}` avec accusé `{status}` |
| robot → page | `state`, `voltage`, `gps`, `position {point, quality, index}`, `previous_track`, `instructions`, `field_draft`, `fields_changed`, `statistics`, `notification`, `work_started` |

La page envoie le stop par Socket.IO, puis par HTTP avec le même `id` sans accusé au bout d'une seconde.
Client Socket.IO version 2 (Flask-SocketIO 4 sur le robot).

## Page

- Fichiers statiques. `ui/js/robot-client.js` est le seul module qui parle au robot.
- Adresse du robot : celle de la page, ou `/ui/?robot=http://ADRESSE`.
- Autre adresse que celle de la page : le robot la refuse par défaut. Il faut donner `allowed_origins` à `register_ui_api`
  et `cors_allowed_origins` à `SocketIO`. Une page HTTPS ne peut pas joindre un robot en HTTP (règle du navigateur).
- Sans Internet, les zones restent utilisables sur un plan dessiné à la place de Mapbox.
- Le jeton public Mapbox de l'ancienne page est recopié dans `ui/js/map.js` : il est visible par tous.
- Restent sur l'ancienne page : calibration, contrôle des actionneurs, analyse VESC, audit et pénétrométrie, redémarrage de la machine.
- Sur ordinateur, `/ui/` ouvre `phone.html` : la page dans un téléphone de 412 × 839 points, réduit en entier si la fenêtre est petite.
- Différences voulues : pas de flèches du clavier, message de déconnexion au lieu d'un rechargement, longueur visible seulement une fois les deux points mesurés, stop visible même sans zone.

## Robot simulé

```
cd uiWebRobot
python -m simulator --port 8000      # paquets : deploy/ui-simulator/requirements.txt
```

`/ui/` montre la page, `/sim/` le panneau de pannes : bumper, GPS perdu, batterie faible, blocage, plantage de `main.py`,
erreur, coupure réseau. VM de dev : `deploy/ui-simulator/`.

Ce que le simulateur ne prouve pas : freinage, liaison série, passage du matériel entre l'interface et `main.py`, vraie
caméra, vraies durées. Il traite proprement un stop pendant le chargement de `main.py`, le vrai robot peut-être pas.
Les états sont recopiés à la main : un changement dans `state_machine/states` est à reporter dans `simulator/states.py`.

## Tests

| Commande | Effet |
|---|---|
| `python -m unittest discover -s tests/ui_api` | contrat complet, sur un simulateur lancé par les tests (paquet `requests` en plus) |
| `python -m unittest tests.ui_browser.test_phone` | page au format téléphone, avec captures (Playwright) |
| `python3 tests/ui_api/check_robot.py http://ROBOT` | vrai robot : lectures et demandes refusées, **aucun mouvement** |

Ne lance jamais les deux premiers contre un robot.

## Essai sur le robot

1. Robot sur cales, arrêt d'urgence à portée. Note la branche en cours : `git branch --show-current`.
2. `git fetch origin dev_ui_decoupling && git checkout dev_ui_decoupling && sudo systemctl restart UI`
3. `/` doit marcher comme avant. Puis `python3 tests/ui_api/check_robot.py http://ROBOT`.
4. Sur `/ui/`, dans l'ordre : contrôle, tension, GPS, zones, réglages, joystick (lâcher, couper le Wi-Fi), stop pendant
   le travail, puis au sol : création de zone et stop, départ, reprise.
5. Compare le délai du joystick avec `/`.

Retour arrière immédiat : ouvrir `/`. Complet : `git checkout ANCIENNE_BRANCHE && sudo systemctl restart UI`.
Pour couper seulement l'API : retirer l'appel `self.__init_ui_api()` dans `application.py`.

## Problèmes connus, non corrigés ici

- Création de zone : le robot avance sans limite jusqu'au stop, même si le téléphone est déconnecté.
- Après le deuxième point, le robot manœuvre seul ; `halted` arrête les roues, mais la phase suivante de la manœuvre repart.
- Création de zone : l'attente du GPS au premier point n'a pas de limite.
- Si `main.py` meurt sans l'annoncer, le stop peut ne jamais finir.
- Une erreur de l'interface peut laisser `main.py` en marche.
- Aucune authentification, et plusieurs téléphones peuvent commander en même temps.
- L'API met en file ses propres commandes, pas celles de l'ancienne page. N'utilise pas les deux pages en même temps.
- L'ancienne page garde des actions par GET, dont `/calibrate`, qui bouge l'outil.
