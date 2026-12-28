#!/bin/bash
# Essaie une branche sur un robot depuis une copie, sans toucher au dossier de production.
#
#   essai-ui.sh etat                  ne change rien, montre la version du robot et la place
#   essai-ui.sh preparer [BRANCHE]    copie le dossier, puis change de branche dans la copie
#   essai-ui.sh actualiser [BRANCHE]  met la copie à la dernière version de la branche, puis relance l'interface si elle sert
#   essai-ui.sh demarrer              le service UI utilise la copie, jusqu'au prochain redémarrage
#   essai-ui.sh arreter               le service UI reprend le dossier de production
#   essai-ui.sh supprimer             efface la copie
#
# À lancer avec le compte du robot, robot à l'arrêt : actualiser, demarrer et arreter relancent l'interface.
set -euo pipefail

prod="${ROBOT_PROD:-/home/violette/field}"
copie="${prod}_essai_ui"
python="${ROBOT_PYTHON:-/usr/bin/python3.6}"
# Dans /run : un redémarrage du robot l'efface et remet la production.
reglage=/run/systemd/system/UI.service.d/essai-ui.conf

erreur() { echo "ERREUR : $*" >&2; exit 1; }
version() { git -C "$1" log -1 --format='%h %ad %s' --date=short; }
actif() { [ -e "$reglage" ]; }
relancer() { sudo systemctl daemon-reload; sudo systemctl restart UI; }

[ "$(id -u)" != 0 ] || erreur "à lancer avec le compte du robot, pas en root"
[ -d "$prod/.git" ] || erreur "$prod n'est pas un dépôt Git"

etat() {
    echo "Production : $prod"
    echo "  branche  : $(git -C "$prod" branch --show-current 2>/dev/null || git -C "$prod" rev-parse --abbrev-ref HEAD)"
    echo "  version  : $(version "$prod")"
    echo "  modifiés : $(git --no-optional-locks -C "$prod" status --porcelain --untracked-files=no | tr '\n' ' ')"
    if [ -d "$copie" ]; then echo "Copie      : $copie, $(version "$copie")"; else echo "Copie      : aucune"; fi
    if actif; then echo "Service UI : COPIE D'ESSAI"; else echo "Service UI : production"; fi
    echo "Place libre: $(df -h --output=avail "$prod" | tail -1 | tr -d ' ')"
}

preparer() {
    branche="${1:-dev_ui_decoupling}"
    [ ! -e "$copie" ] || erreur "$copie existe déjà : lance d'abord supprimer"
    # Journaux et photos : inutiles. Modèles d'IA : jamais modifiés, la copie les lit dans la production.
    exclus=(--exclude=./logs/* --exclude=./uiWebRobot/logs/* --exclude=./gathered_data/* --exclude=./debug_images/*
        --exclude=./manual_photos_maker/* --exclude=*.trt --exclude=*.weights --exclude=*.onnx)
    besoin=$(($(sudo tar -C "$prod" "${exclus[@]}" -cf - . | wc -c) / 1024))
    libre=$(df -k --output=avail "$prod" | tail -1)
    [ "$libre" -gt $((besoin + 512000)) ] || erreur "pas assez de place : $((besoin / 1024)) Mo à copier, et 500 Mo à garder libres"
    echo "Copie de $((besoin / 1024)) Mo…"
    mkdir "$copie"
    # En cas d'échec, pas de copie à moitié faite
    trap 'sudo rm -rf --one-file-system "$copie"; echo "Copie effacée, production intacte." >&2' EXIT
    sudo tar -C "$prod" "${exclus[@]}" -cf - . | sudo tar -C "$copie" -xpf -
    (cd "$prod" && find . -xdev -type f \( -name '*.trt' -o -name '*.weights' -o -name '*.onnx' \) \
        -not -path './manual_photos_maker/*' -not -path './logs/*' -print0) |
        while IFS= read -r -d '' modele; do sudo ln -s "$prod/${modele#./}" "$copie/${modele#./}"; done
    cd "$copie"
    git fetch origin "$branche"
    git merge-base --is-ancestor HEAD FETCH_HEAD ||
        erreur "le robot a une version qui n'est pas dans $branche : $(version "$prod")"
    git checkout -q -B "$branche" FETCH_HEAD || erreur "des fichiers modifiés sur le robot gênent"
    ! git submodule status | grep -q '^[+U]' || erreur "shared_class n'est pas à la bonne version"
    trap - EXIT
    echo "Prêt : $copie, $(version "$copie")"
}

actualiser() {
    branche="${1:-dev_ui_decoupling}"
    [ -d "$copie/.git" ] || erreur "lance d'abord preparer"
    cd "$copie"
    git fetch origin "$branche"
    # Les zones et réglages modifiés dans la copie sont gardés ; s'ils gênent, rien ne change.
    git checkout -q -B "$branche" FETCH_HEAD || erreur "des fichiers modifiés dans la copie gênent"
    ! git submodule status | grep -q '^[+U]' || erreur "shared_class n'est pas à la bonne version"
    echo "À jour : $copie, $(version "$copie")"
    if actif; then relancer; echo "Interface relancée."; fi
}

demarrer() {
    [ -f "$copie/uiWebRobot/application.py" ] || erreur "lance d'abord preparer"
    sudo mkdir -p "$(dirname "$reglage")"
    printf '[Service]\nWorkingDirectory=%s/uiWebRobot/\nExecStart=\nExecStart=/usr/bin/sudo %s %s/uiWebRobot/application.py\n' \
        "$copie" "$python" "$copie" | sudo tee "$reglage" >/dev/null
    relancer
    echo "Le service UI utilise la copie. Pour revenir : $0 arreter, ou redémarre le robot."
}

arreter() {
    sudo rm -f "$reglage"
    relancer
    echo "Le service UI utilise la production."
}

supprimer() {
    ! actif || erreur "la copie est utilisée : lance d'abord arreter"
    sudo rm -rf --one-file-system "$copie"
    echo "Copie effacée."
}

case "${1:-}" in
    etat | demarrer | arreter | supprimer) "$1" ;;
    preparer | actualiser) "$1" "${2:-}" ;;
    *) sed -n '2,12s/^# \{0,1\}//p' "$0"; exit 1 ;;
esac
