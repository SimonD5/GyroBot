// GYROBOT --> interface web
//____________________________________________


const API_MAPPING = "/api/mapping";

let dernieresDonnees = null;
let derniereErreurReseau = null;
let porteeMax = 5.0; // mètres


//1 Navigation entre les onglets

document.querySelectorAll(".onglet").forEach((bouton) => {
    bouton.addEventListener("click", () => {
        const pageCible = bouton.dataset.page;

        document.querySelectorAll(".onglet").forEach((onglet) => {
            onglet.classList.remove("actif");
        });

        document.querySelectorAll(".page").forEach((page) => {
            page.hidden = page.id !== pageCible;
        });

        bouton.classList.add("actif");
    });
});


//2 Préparation du radar (haut de la page)

const zoneCarte = document.getElementById("zone-carte");

let canvas = null;
let contexte = null;

if (zoneCarte) {
    zoneCarte.innerHTML = "";

    canvas = document.createElement("canvas");
    canvas.id = "canvas-lidar";
    canvas.style.display = "block";

    zoneCarte.appendChild(canvas);
    contexte = canvas.getContext("2d");
}

function redimensionnerCanvas() {
    if (!canvas || !contexte) return;

    const largeur = 500;
    const hauteur = 500;
    const ratio = window.devicePixelRatio || 1;

    canvas.width = largeur * ratio;
    canvas.height = hauteur * ratio;
    canvas.style.width = `${largeur}px`;
    canvas.style.height = `${hauteur}px`;

    contexte.setTransform(ratio, 0, 0, ratio, 0, 0);

    dessinerScan(dernieresDonnees ? (dernieresDonnees.points || []) : []);
}

window.addEventListener("resize", redimensionnerCanvas);


//3 Dessin du radar LiDAR

function dessinerScan(points) {
    if (!canvas || !contexte) return;

    const largeur = canvas.clientWidth;
    const hauteur = canvas.clientHeight;

    const centreX = largeur / 2;
    const centreY = hauteur / 2;

    const rayonMax = Math.min(largeur, hauteur) * 0.42;

    contexte.clearRect(0, 0, largeur, hauteur);

    // fond
    contexte.fillStyle = "#101820";
    contexte.fillRect(0, 0, largeur, hauteur);

    // Secteur avant de 45°
    contexte.beginPath();
    contexte.moveTo(centreX, centreY);
    contexte.arc(
        centreX,
        centreY,
        rayonMax,
        -Math.PI / 2 - Math.PI / 8,
        -Math.PI / 2 + Math.PI / 8
    );
    contexte.closePath();
    contexte.fillStyle = "rgba(54, 211, 153, 0.25)";
    contexte.fill();

    // cercles de distance
    contexte.strokeStyle = "#344653";
    contexte.lineWidth = 1;
    contexte.fillStyle = "#b8c7d1";
    contexte.font = "11px sans-serif";

    for (let distance = 1; distance <= porteeMax; distance++) {
        const rayon = (distance / porteeMax) * rayonMax;

        contexte.beginPath();
        contexte.arc(centreX, centreY, rayon, 0, Math.PI * 2);
        contexte.stroke();

        contexte.fillText(`${distance} m`, centreX + 5, centreY - rayon + 12);
    }

    // Croix diagonale du radar
    contexte.beginPath();
    contexte.moveTo(centreX - rayonMax, centreY - rayonMax);
    contexte.lineTo(centreX + rayonMax, centreY + rayonMax);
    contexte.moveTo(centreX + rayonMax, centreY - rayonMax);
    contexte.lineTo(centreX - rayonMax, centreY + rayonMax);
    contexte.strokeStyle = "#657786";
    contexte.lineWidth = 1;
    contexte.stroke();

    // points détectés par le lidar
    contexte.fillStyle = "#36d399";

    for (const point of points) {
        const distance = Number(point.distance);
        const angle = Number(point.angle);

        if (!Number.isFinite(distance) ||
            !Number.isFinite(angle) ||
            distance <= 0 ||
            distance > porteeMax) {
            continue;
        }

        // Rotation du radar de 90° vers la gauche
        const angleCorrige = angle * Math.PI / 180 + Math.PI / 2;

        const x = centreX + Math.cos(angleCorrige) * distance / porteeMax * rayonMax;
        const y = centreY - Math.sin(angleCorrige) * distance / porteeMax * rayonMax;

        contexte.beginPath();
        contexte.arc(x, y, 2, 0, Math.PI * 2);
        contexte.fill();
    }

    // position du LiDAR au centre
    contexte.fillStyle = "#ffffff";
    contexte.beginPath();
    contexte.arc(centreX, centreY, 4, 0, Math.PI * 2);
    contexte.fill();
}

// Réglage de la portée (branché UNE seule fois, hors de dessinerScan)
document.getElementById("portee-lidar")?.addEventListener("change", function () {
    porteeMax = Number(this.value);
    dessinerScan(dernieresDonnees ? (dernieresDonnees.points || []) : []);
});

redimensionnerCanvas();


//4 Mise à jour des informations en temps réel

function afficherDonnees(donnees) {
    dernieresDonnees = donnees;

    const etatConnexion = document.getElementById("etat-connexion");
    const etatLidar = document.getElementById("etat-lidar");
    const etatRobot = document.getElementById("etat-robot");
    const distanceMinimale = document.getElementById("distance-minimale");
    const distanceDevant = document.getElementById("distance-devant");
    const nombreMesures = document.getElementById("nombre-mesures");
    const etatMapping = document.getElementById("etat-mapping");
    const derniereMaj = document.getElementById("derniere-maj");
    const connexionReseau = document.getElementById("connexion-reseau");
    const etatProgramme = document.getElementById("etat-programme");

    const points = Array.isArray(donnees.points) ? donnees.points : [];

    if (etatConnexion) etatConnexion.textContent = "● Serveur connecté";

    if (etatLidar) {
        etatLidar.textContent = donnees.erreur
            ? "Erreur LiDAR"
            : donnees.actif ? "Scan en cours" : "En attente";
    }

    if (etatRobot) etatRobot.textContent = "Supervision";
    if (nombreMesures) nombreMesures.textContent = points.length;

    if (etatMapping) {
        etatMapping.textContent = donnees.erreur
            ? `Erreur : ${donnees.erreur}`
            : donnees.actif ? "Scan LiDAR en cours" : "Scan arrêté";
    }

    if (connexionReseau) connexionReseau.textContent = "Connecté au serveur";

    if (etatProgramme) {
        etatProgramme.textContent = donnees.erreur
            ? `Erreur : ${donnees.erreur}`
            : "Fonctionnement normal";
    }

    if (derniereMaj) derniereMaj.textContent = new Date().toLocaleTimeString("fr-FR");

    if (points.length > 0) {
        const distances = points
            .map((point) => Number(point.distance))
            .filter((d) => Number.isFinite(d) && d > 0);

        if (distances.length > 0 && distanceMinimale) {
            distanceMinimale.textContent = `${Math.min(...distances).toFixed(2)} m`;
        }

        // Secteur frontal : angles proches de 0°
        const distancesDevant = points
            .filter((point) => {
                const angle = Number(point.angle);
                return angle <= 15 || angle >= 345;
            })
            .map((point) => Number(point.distance))
            .filter((d) => Number.isFinite(d) && d > 0);

        if (distanceDevant && distancesDevant.length > 0) {
            distanceDevant.textContent = `${Math.min(...distancesDevant).toFixed(2)} m`;
        }
    }

    dessinerScan(points);
}


//5 Communication avec Flask

async function actualiserScan() {
    try {
        const reponse = await fetch(API_MAPPING, { method: "GET", cache: "no-store" });

        if (!reponse.ok) throw new Error(`Erreur HTTP ${reponse.status}`);

        const donnees = await reponse.json();

        derniereErreurReseau = null;
        afficherDonnees(donnees);

    } catch (erreur) {
        if (derniereErreurReseau !== erreur.message) {
            console.error("Connexion au serveur impossible :", erreur);
            derniereErreurReseau = erreur.message;
        }

        const etatConnexion = document.getElementById("etat-connexion");
        if (etatConnexion) etatConnexion.textContent = "● Serveur inaccessible";
    }
}


//6 Démarrage et arrêt du scan

async function envoyerCommande(action) {
    try {
        const reponse = await fetch(`${API_MAPPING}/${action}`, { method: "POST" });

        if (!reponse.ok) throw new Error(`Erreur HTTP ${reponse.status}`);

        await actualiserScan();

    } catch (erreur) {
        console.error(`Impossible de ${action} le scan :`, erreur);
        alert("Impossible d'envoyer la commande. Vérifie que le serveur Flask fonctionne.");
    }
}

document.getElementById("demarrer-mapping")
    ?.addEventListener("click", () => envoyerCommande("demarrer"));

document.getElementById("arreter-mapping")
    ?.addEventListener("click", () => envoyerCommande("arreter"));


//7 Export des mesures en CSV

document.getElementById("exporter-donnees")
    ?.addEventListener("click", () => {
        if (!dernieresDonnees ||
            !Array.isArray(dernieresDonnees.points) ||
            dernieresDonnees.points.length === 0) {
            alert("Aucune mesure à exporter.");
            return;
        }

        const lignes = [
            "angle_deg,distance_m,x_m,y_m",
            ...dernieresDonnees.points.map((p) =>
                [p.angle, p.distance, p.x, p.y].join(",")
            )
        ];

        const fichier = new Blob([lignes.join("\n")], { type: "text/csv;charset=utf-8;" });
        const url = URL.createObjectURL(fichier);
        const lien = document.createElement("a");

        lien.href = url;
        lien.download = "gyrobot_scan_lidar.csv";
        lien.click();

        URL.revokeObjectURL(url);
    });


/* ==========================================
   8 - CARTOGRAPHIE GLOBALE (bas de la page)
========================================== */

const zoneCarteGlobale = document.getElementById("zone-carte-globale");

let canvasGlobal = null;
let contexteGlobal = null;

if (zoneCarteGlobale) {
    canvasGlobal = document.createElement("canvas");
    canvasGlobal.id = "canvas-cartographie";
    canvasGlobal.width = 700;
    canvasGlobal.height = 700;

    zoneCarteGlobale.appendChild(canvasGlobal);
    contexteGlobal = canvasGlobal.getContext("2d");
}

function dessinerCarteGlobale(donnees) {
    if (!canvasGlobal || !contexteGlobal) return;

    const largeur = canvasGlobal.width;
    const hauteur = canvasGlobal.height;
    const centreX = largeur / 2;
    const centreY = hauteur / 2;

    contexteGlobal.clearRect(0, 0, largeur, hauteur);
    contexteGlobal.fillStyle = "#101820";
    contexteGlobal.fillRect(0, 0, largeur, hauteur);

    const points = donnees.points_carte || [];

    if (points.length === 0) {
        contexteGlobal.fillStyle = "#b8c7d1";
        contexteGlobal.font = "18px sans-serif";
        contexteGlobal.textAlign = "center";
        contexteGlobal.fillText("En attente de scans...", centreX, centreY);
        contexteGlobal.textAlign = "left";
        return;
    }

    // Limites de la carte (boucle : Math.min(...tableau) plante sur les gros tableaux)
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const p of points) {
        if (p[0] < minX) minX = p[0];
        if (p[0] > maxX) maxX = p[0];
        if (p[1] < minY) minY = p[1];
        if (p[1] > maxY) maxY = p[1];
    }

    const marge = 1.0;
    const largeurCarte = maxX - minX + marge * 2;
    const hauteurCarte = maxY - minY + marge * 2;

    const echelle = Math.min(
        (largeur - 60) / largeurCarte,
        (hauteur - 60) / hauteurCarte
    );

    const centreCarteX = (minX + maxX) / 2;
    const centreCarteY = (minY + maxY) / 2;

    function convertirXY(x, y) {
        return {
            px: centreX + (x - centreCarteX) * echelle,
            py: centreY - (y - centreCarteY) * echelle
        };
    }

    // Points accumulés
    contexteGlobal.fillStyle = "#36d399";
    for (const point of points) {
        const pos = convertirXY(point[0], point[1]);
        contexteGlobal.beginPath();
        contexteGlobal.arc(pos.px, pos.py, 2, 0, Math.PI * 2);
        contexteGlobal.fill();
    }

    // Position et orientation du robot
    const robot = donnees.position_robot;

    if (robot) {
        const pos = convertirXY(robot.x, robot.y);

        contexteGlobal.fillStyle = "#ffffff";
        contexteGlobal.beginPath();
        contexteGlobal.arc(pos.px, pos.py, 6, 0, Math.PI * 2);
        contexteGlobal.fill();

        const longueur = 25;
        const angle = robot.theta * Math.PI / 180;

        contexteGlobal.strokeStyle = "#ffb84d";
        contexteGlobal.lineWidth = 3;
        contexteGlobal.beginPath();
        contexteGlobal.moveTo(pos.px, pos.py);
        contexteGlobal.lineTo(
            pos.px + Math.cos(angle) * longueur,
            pos.py - Math.sin(angle) * longueur
        );
        contexteGlobal.stroke();
    }
}

function afficherCarteGlobale(donnees) {
    dessinerCarteGlobale(donnees);

    const robot = donnees.position_robot || { x: 0, y: 0, theta: 0 };

    const nombreScans = document.getElementById("nombre-scans-carte");
    if (nombreScans) nombreScans.textContent = donnees.nombre_scans ?? 0;

    const positionX = document.getElementById("position-x");
    if (positionX) positionX.textContent = robot.x.toFixed(2);

    const positionY = document.getElementById("position-y");
    if (positionY) positionY.textContent = robot.y.toFixed(2);

    const orientation = document.getElementById("orientation-robot");
    if (orientation) orientation.textContent = robot.theta.toFixed(1);

    const statut = document.getElementById("statut-icp");
    if (statut) statut.textContent = donnees.statut_icp ?? "--";

    const erreur = document.getElementById("erreur-icp");
    if (erreur) {
        erreur.textContent = donnees.erreur_icp !== null && donnees.erreur_icp !== undefined
            ? donnees.erreur_icp.toFixed(3)
            : "--";
    }
}


/* ==========================================
   9 - RESET DE LA CARTOGRAPHIE
========================================== */

// Pendant le reset, on ignore les réponses de scan déjà en vol :
// sinon elles redessineraient l'ancienne carte juste après la remise à zéro.
let resetEnCours = false;

const boutonReset = document.getElementById("reset-cartographie");

boutonReset?.addEventListener("click", async () => {
    if (resetEnCours) return;

    resetEnCours = true;
    boutonReset.disabled = true;
    const texteInitial = boutonReset.textContent;
    boutonReset.textContent = "Réinitialisation...";

    try {
        const reponse = await fetch("/api/cartographie/reset", { method: "POST" });

        if (!reponse.ok) throw new Error(`Erreur HTTP ${reponse.status}`);

        const resultat = await reponse.json();

        // Redessine tout de suite la carte vide
        afficherCarteGlobale(resultat.cartographie);

    } catch (erreur) {
        console.error("Impossible de réinitialiser la carte :", erreur);
        alert("Impossible de réinitialiser la carte.");

    } finally {
        // petit délai pour laisser passer les anciennes réponses encore en vol
        setTimeout(() => {
            resetEnCours = false;
            boutonReset.disabled = false;
            boutonReset.textContent = texteInitial;
        }, 600);
    }
});


/* ==========================================
   ACTUALISATION
========================================== */

// Radar : lecture continue du dernier tour LiDAR, toutes les 250 ms
actualiserScan();
setInterval(actualiserScan, 250);

// Carte globale : requête séparée et plus lente, pour ne pas ralentir le radar
let carteEnCours = false;

async function actualiserCarteGlobale() {
    if (resetEnCours || carteEnCours) return;

    carteEnCours = true;

    try {
        const reponse = await fetch("/api/cartographie", { cache: "no-store" });

        if (!reponse.ok) throw new Error(`Erreur HTTP ${reponse.status}`);

        const donnees = await reponse.json();

        // Un reset a pu avoir lieu pendant la requête : on ignore cette réponse
        if (!resetEnCours) afficherCarteGlobale(donnees);

    } catch (erreur) {
        console.error("Erreur de récupération de la carte :", erreur);

    } finally {
        carteEnCours = false;
    }
}

actualiserCarteGlobale();
setInterval(actualiserCarteGlobale, 500);