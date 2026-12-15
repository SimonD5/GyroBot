import asyncio
import math
import os
import threading
import time

from scanner import RPLidar


class Mapping:
    def __init__(self, port=None, baudrate=460800):
        port_par_defaut = "COM6" if os.name == "nt" else "/dev/ttyUSB0"
        self.port = port or os.environ.get("GYROBOT_LIDAR_PORT") or port_par_defaut
        self.baudrate = baudrate
        self.etat = "arrete"
        self.erreur = None
        self.points = []
        self.numero_tour = 0
        self.angle_zero = 0.0
        self.frequence_hz = None
        self.dernier_tour = None
        self.mise_a_jour = None

        self.verrou = threading.Lock()
        self.demande_arret = threading.Event()
        self.thread = None

    def demarrer(self):
        with self.verrou:
            if self.thread is not None:
                return self.etat != "arret"

            self.demande_arret.clear()
            self._effacer_trame()
            self.etat = "demarrage"
            self.erreur = None
            thread = threading.Thread(target=self._lire_lidar, daemon=True)
            thread.start()
            self.thread = thread
            return True

    def _lire_lidar(self):
        asyncio.run(self._ouvrir_lidar())

    async def _ouvrir_lidar(self):
        lidar = None
        erreur = None
        try:
            lidar = RPLidar(self.port, baudrate=self.baudrate)
            if not self.demande_arret.is_set():
                await self._gerer_scan(lidar)
        except Exception as exc:
            erreur = str(exc) or type(exc).__name__
        finally:
            if lidar is not None:
                try:
                    lidar.shutdown()
                except Exception as exc:
                    erreur = erreur or f"Fermeture du lidar impossible : {exc}"

            with self.verrou:
                self.erreur = erreur
                self.etat = "erreur" if erreur else "arrete"
                self.thread = None

    async def _gerer_scan(self, lidar):
        tache_scan = asyncio.create_task(lidar.simple_scan())
        debut_tour = None
        points_tour = []
        echeance = time.monotonic() + 5.0

        try:
            while not self.demande_arret.is_set():
                if tache_scan.done():
                    await tache_scan
                    raise RuntimeError("Le flux du lidar s'est interrompu.")
                if time.monotonic() >= echeance:
                    raise TimeoutError("Aucun tour complet reçu du lidar.")

                try:
                    mesure = lidar.output_queue.get_nowait()
                except asyncio.QueueEmpty:
                    try:
                        mesure = await asyncio.wait_for(lidar.output_queue.get(), 0.25)
                    except asyncio.TimeoutError:
                        continue
                lidar.output_queue.task_done()

                if mesure["debut_tour"]:
                    maintenant = time.monotonic()
                    if debut_tour is not None:
                        self._publier_tour(points_tour, maintenant, debut_tour)
                        echeance = maintenant + 3.0
                    debut_tour = maintenant
                    points_tour = []

                distance_mm = mesure["d_mm"]
                if debut_tour is not None and distance_mm is not None:
                    points_tour.append((mesure["a_deg"], distance_mm / 1000))
        finally:
            lidar.stop_event.set()
            tache_scan.cancel()
            await asyncio.gather(tache_scan, return_exceptions=True)

    def _publier_tour(self, points, maintenant, debut_tour):
        with self.verrou:
            if self.demande_arret.is_set():
                return

            self.etat = "scan"
            self.points = points
            self.numero_tour += 1
            self.dernier_tour = maintenant
            self.mise_a_jour = time.time()
            duree_tour = maintenant - debut_tour
            self.frequence_hz = round(1 / duree_tour, 2) if duree_tour > 0 else None

    def arreter(self):
        with self.verrou:
            if self.thread is not None:
                self.etat = "arret"
                self.demande_arret.set()
            return self.thread

    def fermer(self):
        thread = self.arreter()
        if thread is not None:
            thread.join()

    def definir_zero(self, angle):
        with self.verrou:
            self.angle_zero = angle

    def _effacer_trame(self):
        self.points = []
        self.numero_tour += 1
        self.frequence_hz = None
        self.dernier_tour = None
        self.mise_a_jour = None

    def reinitialiser(self):
        with self.verrou:
            self._effacer_trame()

    def obtenir_donnees(self):
        with self.verrou:
            angle_zero = self.angle_zero
            points = self.points
            age_ms = (
                round((time.monotonic() - self.dernier_tour) * 1000)
                if self.dernier_tour is not None
                else None
            )
            donnees = {
                "actif": self.etat in ("demarrage", "scan"),
                "etat": self.etat,
                "erreur": self.erreur,
                "position": {"x": 0.0, "y": 0.0, "angle": 0.0},
                "mise_a_jour": self.mise_a_jour,
                "numero_tour": self.numero_tour,
                "frequence_hz": self.frequence_hz,
                "age_ms": age_ms,
                "angle_zero": angle_zero,
                "port": self.port,
                "baudrate": self.baudrate,
            }

        mesures = []
        for angle_brut, distance in points:
            angle = (angle_brut - angle_zero) % 360
            rad = math.radians(angle)
            mesures.append({
                "angle": angle,
                "distance": distance,
                "x": round(distance * math.cos(rad), 4),
                "y": round(distance * math.sin(rad), 4),
            })
        donnees["points"] = mesures
        return donnees


mapping = Mapping()
