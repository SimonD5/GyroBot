(() => {
    'use strict';

    const api = '/api/mapping';
    const carte = document.querySelector('#lidar-carte');
    const repere = carte.querySelector('#lidar-repere');
    const pointsCarte = carte.querySelector('#lidar-points');
    const apercu = document.querySelector('#lidar-points-apercu');
    const anneaux = [...carte.querySelectorAll('[data-lidar-anneau]')];
    const vue = document.querySelector('#lidar-vue');
    const statut = document.querySelector('#lidar-etat');
    const angle = document.querySelector('#lidar-angle');
    const mesuresFrequence = document.querySelectorAll('[data-lidar-frequence]');
    const mesuresDistance = [...document.querySelectorAll('[data-lidar-distance]')].map(valeur => ({
        direction: Number(valeur.dataset.lidarDistance),
        valeur,
        jauge: document.querySelector(`[data-lidar-jauge="${valeur.dataset.lidarDistance}"]`)
    }));
    const boutons = [...document.querySelectorAll('[data-lidar-action]')];
    const zoomPlus = document.querySelector('#lidar-zoom-plus');
    const zoomMoins = document.querySelector('#lidar-zoom-moins');
    const exporterPng = document.querySelector('#lidar-png');
    const exporterCsv = document.querySelector('#lidar-csv');
    const nombre = document.querySelector('#lidar-nombre');
    const proche = document.querySelector('#lidar-proche');
    const angleBrut = document.querySelector('#lidar-angle-brut');
    const angleApplique = document.querySelector('#lidar-angle-applique');
    const age = document.querySelector('#lidar-age');
    const port = document.querySelector('#lidar-port');

    const portees = [0.75, 1.5, 3, 6, 12];
    const rayon = 255;
    const format = new Intl.NumberFormat('fr-FR', { maximumFractionDigits: 2 });
    const distance = new Intl.NumberFormat('fr-FR', { minimumFractionDigits: 2, maximumFractionDigits: 2 });
    const fichierLocal = location.protocol === 'file:';
    const etats = {
        arrete: 'Scan arrêté',
        demarrage: 'Démarrage du lidar…',
        scan: 'Scan en cours',
        arret: 'Arrêt du lidar…',
        erreur: 'Erreur lidar'
    };
    const messagesCommande = {
        demarrer: 'Démarrage du lidar demandé',
        arreter: 'Arrêt du lidar demandé',
        reinitialiser: 'Carte lidar réinitialisée'
    };

    let zoom = 2;
    let decalageX = 0;
    let decalageY = 0;
    let glissement = null;
    let points = [];
    let donnees = null;
    let connecte = false;
    let lecture = null;
    let commandeEnCours = false;
    let angleModifie = false;
    let messageAction = '';

    function cheminPoints(mesures, echelle) {
        // Dans le repère du robot, x pointe vers l’avant et y vers la droite.
        return mesures.map(({ x, y }) =>
            `M${(y * echelle).toFixed(2)} ${(-x * echelle).toFixed(2)}h.01`
        ).join('');
    }

    function dessinerPoints() {
        pointsCarte.setAttribute('d', cheminPoints(points, rayon / portees[zoom]));
    }

    function placerRepere() {
        repere.setAttribute('transform', `translate(${300 + decalageX} ${260 + decalageY})`);
        vue.textContent = decalageX === 0 && decalageY === 0 ? 'Robot au centre' : 'Vue décalée';
    }

    function changerZoom(pas) {
        zoom += pas;
        anneaux.forEach(anneau => {
            const metres = portees[zoom] * Number(anneau.dataset.lidarAnneau) / 3;
            anneau.textContent = `${format.format(metres)} m`;
        });
        zoomPlus.disabled = zoom === 0;
        zoomMoins.disabled = zoom === portees.length - 1;
        dessinerPoints();
    }

    function afficherMesures() {
        const plusProche = points.reduce(
            (minimum, point) => !minimum || point.distance < minimum.distance ? point : minimum, null
        );
        nombre.textContent = donnees.mise_a_jour === null ? '---' : format.format(points.length);
        proche.textContent = plusProche
            ? `${distance.format(plusProche.distance)} m · ${format.format(plusProche.angle)}°`
            : '--- m · ---°';
        angleBrut.textContent = plusProche
            ? `${format.format((plusProche.angle + donnees.angle_zero) % 360)}°`
            : '---°';

        for (const { direction, valeur, jauge } of mesuresDistance) {
            let minimum = Infinity;
            for (const point of points) {
                const ecart = Math.abs(point.angle - direction);
                if (Math.min(ecart, 360 - ecart) <= 15) {
                    minimum = Math.min(minimum, point.distance);
                }
            }
            valeur.textContent = Number.isFinite(minimum) ? `${distance.format(minimum)} m` : '--- m';
            jauge.style.width = `${Number.isFinite(minimum) ? Math.min(minimum / 12, 1) * 100 : 0}%`;
        }
    }

    function actualiserInterface() {
        const modePc = document.body.classList.contains('pc');
        const etat = donnees?.etat;
        const peutEcrire = modePc && connecte && !commandeEnCours;
        const transitions = {
            demarrer: etat === 'arrete' || etat === 'erreur',
            arreter: etat === 'demarrage' || etat === 'scan',
            zero: true,
            reinitialiser: true
        };
        boutons.forEach(bouton => {
            bouton.disabled = !(peutEcrire && transitions[bouton.dataset.lidarAction]);
        });
        angle.disabled = !peutEcrire;
        exporterPng.disabled = exporterCsv.disabled = points.length === 0;

        const frequence = connecte && etat === 'scan' ? donnees.frequence_hz : null;
        const texteFrequence = Number.isFinite(frequence) ? `${format.format(frequence)} Hz` : '--- Hz';
        mesuresFrequence.forEach(element => { element.textContent = texteFrequence; });
        age.textContent = connecte && Number.isFinite(donnees.age_ms)
            ? `${Math.round(donnees.age_ms)} ms` : '--- ms';

        const message = fichierLocal
            ? 'Ouvre cette IHM à l’adresse du serveur GyroBot pour accéder au lidar.'
            : connecte
                ? (donnees.erreur ? `Erreur lidar · ${donnees.erreur}` : etats[etat])
                : 'Serveur lidar inaccessible';
        const aide = connecte && !modePc ? ' · Prends la main pour commander le lidar.' : '';
        const reste = !connecte && points.length ? ' · Dernier tour reçu affiché.' : '';
        const detail = messageAction ? ` · ${messageAction}` : '';
        const texteStatut = message + aide + reste + detail;
        if (statut.textContent !== texteStatut) {
            statut.textContent = texteStatut;
        }
    }

    async function requete(url, options = {}) {
        const reponse = await fetch(url, { cache: 'no-store', signal: AbortSignal.timeout(3500), ...options });
        const resultat = await reponse.json();
        if (!reponse.ok) {
            throw new Error(resultat.message || `HTTP ${reponse.status}`);
        }
        return resultat;
    }

    async function lireScan() {
        try {
            const nouveau = await requete(api);
            const nouveauTour = !donnees || nouveau.numero_tour !== donnees.numero_tour ||
                nouveau.angle_zero !== donnees.angle_zero || nouveau.mise_a_jour !== donnees.mise_a_jour;
            donnees = nouveau;
            connecte = true;
            if (!angleModifie && angle.valueAsNumber !== donnees.angle_zero) angle.value = donnees.angle_zero;
            angleApplique.textContent = `${format.format(donnees.angle_zero)}°`;
            port.textContent = `${donnees.port} · ${donnees.baudrate} bauds`;
            if (nouveauTour) {
                points = donnees.points;
                dessinerPoints();
                apercu.setAttribute('d', cheminPoints(points.filter(point => point.distance <= 3), 28));
                afficherMesures();
            }
        } catch {
            connecte = false;
        }
        actualiserInterface();
    }

    async function surveiller() {
        if (!commandeEnCours) {
            lecture = lireScan();
            await lecture;
            lecture = null;
        }
        setTimeout(surveiller, connecte ? 200 : 1500);
    }

    async function envoyerCommande(action) {
        messageAction = '';
        const options = { method: 'POST' };
        if (action === 'zero') {
            if (!angle.validity.valid) {
                if (angle.closest('.tab').classList.contains('on')) angle.reportValidity();
                messageAction = 'Indique un angle entre 0° et 359,99° dans Calibration.';
                ajouterLog('WARN', messageAction);
                actualiserInterface();
                return;
            }
            options.headers = { 'Content-Type': 'application/json' };
            options.body = JSON.stringify({ angle: angle.valueAsNumber });
        }

        commandeEnCours = true;
        actualiserInterface();
        try {
            await lecture;
            await requete(`${api}/${action}`, options);
            if (action === 'zero') angleModifie = false;
            ajouterLog('OK', messagesCommande[action] || `Zéro lidar appliqué à ${format.format(angle.valueAsNumber)}°`);
        } catch (erreur) {
            messageAction = `Commande lidar impossible (${erreur.message})`;
            ajouterLog('ERR', messageAction);
        } finally {
            await lireScan();
            commandeEnCours = false;
            actualiserInterface();
        }
    }

    function coordonneesCarte(event) {
        const point = new DOMPoint(event.clientX, event.clientY);
        return point.matrixTransform(carte.getScreenCTM().inverse());
    }

    carte.addEventListener('pointerdown', event => {
        if (event.button !== 0 || glissement) return;
        const point = coordonneesCarte(event);
        glissement = { id: event.pointerId, x: point.x - decalageX, y: point.y - decalageY };
        carte.setPointerCapture(event.pointerId);
    });
    carte.addEventListener('pointermove', event => {
        if (event.pointerId !== glissement?.id) return;
        const point = coordonneesCarte(event);
        decalageX = point.x - glissement.x;
        decalageY = point.y - glissement.y;
        placerRepere();
    });
    carte.addEventListener('lostpointercapture', event => {
        if (event.pointerId === glissement?.id) glissement = null;
    });

    function telecharger(fichier, nom) {
        const url = URL.createObjectURL(fichier);
        const lien = document.createElement('a');
        lien.href = url;
        lien.download = nom;
        lien.click();
        setTimeout(() => URL.revokeObjectURL(url), 3000);
    }

    exporterCsv.addEventListener('click', () => {
        const lignes = ['angle_deg,distance_m,x_avant_m,y_droite_m'];
        for (const { angle, distance, x, y } of points) {
            lignes.push([angle, distance, x, y].join(','));
        }
        telecharger(new Blob([lignes.join('\r\n')], { type: 'text/csv;charset=utf-8' }), 'gyrobot-lidar.csv');
    });

    exporterPng.addEventListener('click', async () => {
        const copie = carte.cloneNode(true);
        copie.setAttribute('width', '1200');
        copie.setAttribute('height', '1040');
        const svg = new XMLSerializer().serializeToString(copie);
        const url = URL.createObjectURL(new Blob([svg], { type: 'image/svg+xml;charset=utf-8' }));
        try {
            const image = new Image();
            image.src = url;
            await image.decode();
            const canvas = document.createElement('canvas');
            canvas.width = 1200;
            canvas.height = 1040;
            canvas.getContext('2d').drawImage(image, 0, 0);
            const fichier = await new Promise(resolve => canvas.toBlob(resolve, 'image/png'));
            if (!fichier) throw new Error('Encodage PNG impossible');
            telecharger(fichier, 'gyrobot-lidar.png');
        } catch {
            messageAction = 'Impossible d’exporter la carte en PNG.';
            actualiserInterface();
        } finally {
            URL.revokeObjectURL(url);
        }
    });

    boutons.forEach(bouton => bouton.addEventListener('click', () => envoyerCommande(bouton.dataset.lidarAction)));
    angle.addEventListener('input', () => { angleModifie = true; });
    document.querySelector('#tk').addEventListener('click', actualiserInterface);
    document.querySelector('#lidar-centrer').addEventListener('click', () => {
        decalageX = decalageY = 0;
        placerRepere();
    });
    zoomPlus.addEventListener('click', () => changerZoom(-1));
    zoomMoins.addEventListener('click', () => changerZoom(1));

    if (fichierLocal) {
        actualiserInterface();
    } else {
        surveiller();
    }
})();
