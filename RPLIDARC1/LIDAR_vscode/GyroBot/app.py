from pathlib import Path

from flask import Flask, jsonify, render_template, request, send_from_directory

from mapping import mapping

app = Flask(__name__)
DOSSIER_IHM = Path(__file__).resolve().parents[3] / "Documentation" / "HMI"


@app.route("/")
def accueil():
    return send_from_directory(DOSSIER_IHM, "IHMV1.html")


@app.route("/lidar.js")
def script_lidar():
    return send_from_directory(DOSSIER_IHM, "lidar.js")


@app.route("/lidar")
def interface_lidar():
    return render_template("index.html")


@app.route("/api/mapping", methods=["GET"])
def obtenir_mapping():
    return jsonify(mapping.obtenir_donnees())


@app.route("/api/mapping/demarrer", methods=["POST"])
def demarrer_mapping():
    if not mapping.demarrer():
        return jsonify({"message": "Attends la fin de l'arrêt du lidar."}), 409
    return jsonify({"message": "Scan demandé"})


@app.route("/api/mapping/arreter", methods=["POST"])
def arreter_mapping():
    mapping.arreter()
    return jsonify({"message": "Arrêt demandé"})


@app.route("/api/mapping/zero", methods=["POST"])
def zero_mapping():
    donnees = request.get_json(silent=True)
    angle = donnees.get("angle") if isinstance(donnees, dict) else None
    if isinstance(angle, bool) or not isinstance(angle, (int, float)) or not 0 <= angle < 360:
        return jsonify({"message": "Indique un angle compris entre 0° et 360° exclu."}), 400
    mapping.definir_zero(angle)
    return jsonify({"message": "Zéro lidar enregistré"})


@app.route("/api/mapping/reinitialiser", methods=["POST"])
def reinitialiser_mapping():
    mapping.reinitialiser()
    return jsonify({"message": "Carte lidar réinitialisée"})


if __name__ == "__main__":
    try:
        app.run(host="0.0.0.0", port=5000, debug=False)
    finally:
        mapping.fermer()
