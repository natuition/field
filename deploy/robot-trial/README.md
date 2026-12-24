# Essai sur un robot, sans toucher à `field`

`essai-ui.sh` copie `/home/violette/field` dans `/home/violette/field_essai_ui`, change de branche dans la copie, puis
dirige le service `UI` vers elle. Le réglage est dans `/run` : **redémarrer le robot remet la production**.

```bash
git clone --depth 1 -b dev_ui_decoupling "$(git -C ~/field remote get-url origin)" ~/essai_outil
E=~/essai_outil/deploy/robot-trial/essai-ui.sh
$E etat         # ne change rien
$E preparer     # copie : le robot continue de marcher comme avant
$E demarrer     # robot sur cales, à l'arrêt
$E actualiser   # dernière version de la branche, sans tout recopier
$E arreter      # retour à la production
$E supprimer    # efface la copie ; puis rm -rf ~/essai_outil
```

`preparer` refuse si la version du robot n'est pas dans la branche, ou s'il ne resterait pas 500 Mo libres.

Ce qui reste commun aux deux versions :

- le matériel : les mouvements sont réels ;
- les autres services (GPS NTRIP, contrôle au démarrage, état du robot), qui restent ceux de la production ;
- la bibliothèque `darknet` et les modèles d'IA, lus dans `field` sans être modifiés : ne supprime pas `field` pendant l'essai.

Les journaux et les photos ne sont pas copiés.

Les zones, réglages et calibrations changés pendant l'essai restent dans la copie, et disparaissent avec elle.
Script utilisé sur SN030 depuis le 24/12/2026, sauf `actualiser`, `arreter` et `supprimer`, essayés sur un faux robot ou pas encore.
