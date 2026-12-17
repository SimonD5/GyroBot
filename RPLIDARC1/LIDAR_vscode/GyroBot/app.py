import threading
import time

from flask import Flask, jsonify, render_template
from mapping import mapping
from cartographie import cartographie

app = Flask(__name__)


def boucle_cartographie():
    """
    Traite TOUS les tours LiDAR, un par un, dans l'ordre.
    (Avant, on ne traitait que le dernier tour à chaque requête du navigateur :
    on en sautait la plupart, donc l'ICP voyait des mouvements 2 à 3 fois plus
    grands qu'en réalité, ce qui le faisait se tromper.)
    """
    while True:
        scans = mapping.recuperer_scans()

        if not scans:
            time.sleep(0.02)
            continue

        for points in scans:
            try:
                cartographie.traiter_scan(points)
            except Exception as erreur:
                print("Erreur cartographie :", repr(erreur))


threading.Thread(target=boucle_cartographie, daemon=True).start()


@app.route("/")
def accueil():
    return render_template("index.html")


@app.route("/api/mapping", methods=["GET"])
def obtenir_mapping():
    donnees = mapping.obtenir_donnees()

    
    return jsonify({
        "actif": donnees["actif"],
        "erreur": donnees["erreur"],
        "points": donnees["points"]
    })


@app.route("/api/mapping/demarrer", methods=["POST"])
def demarrer_mapping():
    mapping.demarrer()
    return jsonify({"message": "Scan demandé"})


@app.route("/api/mapping/arreter", methods=["POST"])
def arreter_mapping():
    mapping.arreter()
    return jsonify({"message": "Arrêt demandé"})


@app.route("/api/cartographie", methods=["GET"])
def obtenir_cartographie():
    return jsonify(cartographie.donnees_carte())


@app.route("/api/cartographie/reset", methods=["POST"])
def reset_cartographie():
    mapping.vider_scans()
    cartographie.reinitialiser()
    return jsonify({
        "message": "Cartographie réinitialisée",
        "cartographie": cartographie.donnees_carte()
    })


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5000, debug=False)