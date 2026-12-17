import threading

import numpy as np

from scan_matching import convertir_scan, icp, icp_multi

# ---------- Réglages ----------
# True  : ICP robuste (prédiction de rotation + plusieurs points de départ),
#         pour suivre les rotations rapides.
# False : ICP simple depuis zéro (comportement de la version précédente),
#         plus prudent mais perd le fil si on tourne vite.
# Si la carte est moins bonne qu'avant, passe-le à False pour comparer.
ICP_ROBUSTE = True

# Un seul point par cellule de la carte (m)
TAILLE_CELLULE = 0.05

# Zone morte : en dessous de ces mouvements, on considère que le robot
# est immobile (le bruit de l'ICP n'est PAS accumulé dans la pose).
SEUIL_TRANSLATION = 0.02   # m
SEUIL_ROTATION = 1.0       # degrés

# Mouvements impossibles entre deux scans (~10 Hz) : on rejette le résultat ICP
MAX_TRANSLATION = 0.50     # m
MAX_ROTATION = 60.0        # degrés

# Erreur ICP au-delà de laquelle l'alignement est jugé mauvais.
# (erreur moyenne des points bien alignés, en m ; typiquement 0.01 à 0.04)
ERREUR_MAX = 0.06

# Après ce nombre de rejets d'affilée, on repart d'un nouveau scan de référence
# (sinon le robot reste bloqué sur une vieille référence et plus rien n'est intégré)
MAX_REJETS = 5


class Cartographie:

    def __init__(self):
        # RLock : traiter_scan() appelle donnees_carte() pendant qu'il tient le verrou
        self.verrou = threading.RLock()
        self._vider()

    def _vider(self):
        # Scan de référence (keyframe) : mis à jour seulement quand le robot a bougé
        self.scan_precedent = None

        # Pose globale initiale du robot
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Carte globale accumulée
        self.carte = []
        self.cellules = set()

        self.erreur_icp = None
        self.nombre_scans = 0
        self.rejets_consecutifs = 0
        self.statut = "En attente de scans"

        # Prédiction de rotation : vitesse (rad par scan) et nb de scans depuis la référence
        self.vitesse_rot = 0.0
        self.scans_depuis_ref = 0

    def reinitialiser(self):
        with self.verrou:
            self._vider()

    def _ajouter_points(self, points_globaux):
        for p in points_globaux:
            cle = (
                int(round(p[0] / TAILLE_CELLULE)),
                int(round(p[1] / TAILLE_CELLULE))
            )
            if cle in self.cellules:
                continue
            self.cellules.add(cle)
            self.carte.append([round(float(p[0]), 3), round(float(p[1]), 3)])

    def traiter_scan(self, points_lidar):
        with self.verrou:
            return self._traiter_scan(points_lidar)

    def _rejeter(self, scan, raison):
        self.rejets_consecutifs += 1
        self.statut = f"Rejeté : {raison}"

        if self.rejets_consecutifs >= MAX_REJETS:
            # On repart d'une nouvelle référence (la pose reste inchangée)
            self.scan_precedent = scan
            self.rejets_consecutifs = 0
            self.scans_depuis_ref = 0
            self.vitesse_rot = 0.0
            self.statut += " → référence réinitialisée"

        return self.donnees_carte()

    def _traiter_scan(self, points_lidar):

        scan = convertir_scan(points_lidar)

        if len(scan) < 10:
            self.statut = "Scan trop pauvre (moins de 10 points)"
            return self.donnees_carte()

        # Chaque nouveau tour LiDAR reçu est compté, qu'il soit intégré ou non
        self.nombre_scans += 1

        # Premier scan : origine de la carte
        if self.scan_precedent is None:
            self.scan_precedent = scan

            points_globaux = self.transformer_points(
                scan, self.x, self.y, self.theta
            )
            self._ajouter_points(points_globaux)
            self.scans_depuis_ref = 0
            self.statut = "Premier scan : origine de la carte"

            return self.donnees_carte()

        # Alignement du scan actuel sur le scan de référence
        self.scans_depuis_ref += 1

        # On suppose que la rotation continue à la même vitesse que juste avant
        if ICP_ROBUSTE:
            resultat = icp_multi(
                scan,
                self.scan_precedent,
                init_theta=self.vitesse_rot * self.scans_depuis_ref,
                iterations=20,
                seuil=0.30
            )
        else:
            resultat = icp(
                scan,
                self.scan_precedent,
                iterations=20,
                seuil=0.30
            )

        if resultat is None:
            return self._rejeter(scan, "ICP sans résultat")

        R = resultat["rotation"]
        t = resultat["translation"]
        erreur = float(resultat["erreur"])

        self.erreur_icp = erreur

        # ICP donne la transformation repère actuel -> repère de référence :
        #     p_reference = R @ p_actuel + t
        # C'est directement la pose du robot actuel DANS le repère de référence.
        d_theta = float(np.arctan2(R[1, 0], R[0, 0]))
        d_trans = float(np.linalg.norm(t))
        d_theta_deg = abs(np.degrees(d_theta))

        if erreur > ERREUR_MAX:
            return self._rejeter(
                scan, f"erreur ICP {erreur:.3f} > {ERREUR_MAX}"
            )

        if d_trans > MAX_TRANSLATION or d_theta_deg > MAX_ROTATION:
            return self._rejeter(
                scan,
                f"mouvement trop grand ({d_trans:.2f} m, {d_theta_deg:.1f}°)"
            )

        self.rejets_consecutifs = 0

        # Robot immobile : on ne touche ni à la pose ni à la référence
        if d_trans < SEUIL_TRANSLATION and d_theta_deg < SEUIL_ROTATION:
            self.vitesse_rot = 0.0
            self.statut = "Robot immobile (aucun mouvement détecté)"
            return self.donnees_carte()

        # Mise à jour de la pose globale
        rotation_globale = np.array([
            [np.cos(self.theta), -np.sin(self.theta)],
            [np.sin(self.theta),  np.cos(self.theta)]
        ])

        mouvement_global = rotation_globale @ t

        self.x += float(mouvement_global[0])
        self.y += float(mouvement_global[1])
        self.theta += d_theta

        self.vitesse_rot = d_theta / self.scans_depuis_ref
        self.scans_depuis_ref = 0

        points_globaux = self.transformer_points(
            scan, self.x, self.y, self.theta
        )
        self._ajouter_points(points_globaux)

        # Le scan actuel devient la nouvelle référence
        self.scan_precedent = scan
        self.statut = f"Mouvement intégré ({d_trans:.2f} m, {d_theta_deg:.1f}°)"

        return self.donnees_carte()

    def transformer_points(self, points, x, y, theta):

        rotation = np.array([
            [np.cos(theta), -np.sin(theta)],
            [np.sin(theta),  np.cos(theta)]
        ])

        return (rotation @ points.T).T + np.array([x, y])

    def donnees_carte(self):
        with self.verrou:
            return {
                "points_carte": list(self.carte),
                "position_robot": {
                    "x": float(self.x),
                    "y": float(self.y),
                    "theta": float(np.degrees(self.theta))
                },
                "nombre_scans": self.nombre_scans,
                "erreur_icp": self.erreur_icp,
                "statut_icp": self.statut
            }


# Instance globale de cartographie
cartographie = Cartographie()