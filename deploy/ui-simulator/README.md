# Robot simulé dans une VM de dev

Contrat et essais : `docs/ui-api.md`. Rien de `config/` n'est copié.

```
dev-vm creer field-ui --description "Robot simulé pour essayer la nouvelle page téléphone de field, sans robot ni donnée client."
deploy/ui-simulator/deploy.sh field-ui
curl http://10.10.0.103:8000/api/v1/state        # adresse donnée par dev-vm lister
dev-publier ajouter field-ui 10.10.0.103 8000
```

`deploy.sh` sert aussi à mettre à jour. Le service est `field-ui`, les zones fictives sont dans `/var/lib/field-ui`.
Taille par défaut suffisante : 1 processeur, 1 Go, 8 Go.

Test navigateur, dans la VM :

```
python3 -m venv ~/venv-browser && ~/venv-browser/bin/pip install playwright
~/venv-browser/bin/playwright install --with-deps --only-shell chromium
cd /opt/field-ui && UI_PYTHON=/opt/field-ui-venv/bin/python UI_SCREENSHOTS=~/shots \
    ~/venv-browser/bin/python -m unittest tests.ui_browser.test_phone
```
