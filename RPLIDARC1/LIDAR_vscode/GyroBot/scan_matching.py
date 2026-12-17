"""
Alignement de scans LiDAR (ICP point-à-ligne, numpy uniquement).

convertir_scan(points) -> tableau (N, 2) en mètres
icp(source, target, ...) -> {"rotation", "translation", "erreur", "ratio"} ou None
    avec  p_target ≈ rotation @ p_source + translation

Pourquoi point-à-ligne : un LiDAR renvoie peu de points (~400 par tour). Avec
l'ICP point-à-point classique, les points glissent le long des murs et la
rotation est sous-estimée. Ici chaque point est ramené sur la LIGNE locale du
mur (normale estimée sur ses voisins), ce qui est bien plus précis.
"""

import numpy as np

DISTANCE_MIN = 0.15     # m : points trop proches = bruit
DISTANCE_MAX = 5.0      # m : points lointains = peu fiables
TAILLE_VOXEL = 0.03     # m : un point par cellule (répartition uniforme)
MAX_POINTS = 400        # nombre max de points utilisés par l'ICP
VOISINS_NORMALE = 6     # voisins utilisés pour estimer la direction d'un mur


def _reduire(points, max_points=MAX_POINTS):
    """Un point par cellule de TAILLE_VOXEL, puis plafonne à max_points."""
    if len(points) == 0:
        return points

    cles = np.floor(points / TAILLE_VOXEL).astype(np.int64)
    _, indices = np.unique(cles, axis=0, return_index=True)
    points = points[np.sort(indices)]

    if len(points) > max_points:
        pas = len(points) / max_points
        points = points[(np.arange(max_points) * pas).astype(int)]

    return points


def convertir_scan(points_lidar):
    """Liste de dicts {"x","y","distance",...} -> tableau numpy (N, 2) filtré."""
    if not points_lidar:
        return np.empty((0, 2))

    xy = np.array(
        [[p["x"], p["y"]] for p in points_lidar],
        dtype=float
    )

    xy = xy[np.all(np.isfinite(xy), axis=1)]

    distances = np.linalg.norm(xy, axis=1)
    xy = xy[(distances >= DISTANCE_MIN) & (distances <= DISTANCE_MAX)]

    return _reduire(xy)


def _plus_proches(src, target):
    """Pour chaque point de src : indice et distance du plus proche point de target."""
    d2 = ((src[:, None, :] - target[None, :, :]) ** 2).sum(axis=2)
    indices = d2.argmin(axis=1)
    distances = np.sqrt(d2[np.arange(len(src)), indices])
    return indices, distances


def calculer_normales(points, k=VOISINS_NORMALE):
    """Direction normale (perpendiculaire au mur) estimée autour de chaque point."""
    k = min(k, len(points))

    d2 = ((points[:, None, :] - points[None, :, :]) ** 2).sum(axis=2)
    voisins = np.argsort(d2, axis=1)[:, :k]

    groupes = points[voisins]                       # (N, k, 2)
    groupes = groupes - groupes.mean(axis=1, keepdims=True)
    covariances = np.einsum("nki,nkj->nij", groupes, groupes)

    _, vecteurs = np.linalg.eigh(covariances)       # valeurs propres croissantes
    return vecteurs[:, :, 0]                        # plus petite = normale


def _rotation(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s], [s, c]])


def icp(source, target, iterations=20, seuil=0.30,
        tolerance=1e-6, ratio_min=0.4, seuil_final=0.10,
        init_theta=0.0, init_t=(0.0, 0.0), normales_target=None):
    """
    Aligne `source` sur `target`.

    - seuil : distance max d'appariement au début (elle diminue ensuite)
    - ratio_min : part minimale de points de source bien alignés, sinon None
    - init_theta, init_t : estimation de départ du mouvement (rad, m)
    - normales_target : normales déjà calculées de target (sinon calculées ici)
    """
    source = np.asarray(source, dtype=float)
    target = np.asarray(target, dtype=float)

    if len(source) < 10 or len(target) < 10:
        return None

    if normales_target is None:
        normales_target = calculer_normales(target)

    R_total = _rotation(init_theta)
    t_total = np.asarray(init_t, dtype=float)
    src = (R_total @ source.T).T + t_total
    erreur_precedente = np.inf

    for i in range(iterations):
        # Le seuil d'appariement diminue : approche grossière puis fine
        seuil_i = max(seuil_final, seuil * (0.7 ** i))

        indices, distances = _plus_proches(src, target)

        masque = distances < seuil_i

        # Version "trimmed" : on garde au plus les 80 % meilleurs appariements
        if masque.sum() > 10:
            limite = np.percentile(distances[masque], 80)
            masque &= distances <= limite

        if masque.sum() < 10:
            return None

        A = src[masque]
        B = target[indices[masque]]
        N = normales_target[indices[masque]]

        # Moindres carrés linéarisés sur [dθ, tx, ty] :
        #   minimiser  Σ ( N · (A + dθ·perp(A) + t − B) )²
        perp = np.column_stack((-A[:, 1], A[:, 0]))
        J = np.column_stack(((N * perp).sum(axis=1), N[:, 0], N[:, 1]))
        b = -(N * (A - B)).sum(axis=1)

        x, *_ = np.linalg.lstsq(J, b, rcond=None)
        d_theta, tx, ty = x

        R = _rotation(d_theta)
        t = np.array([tx, ty])

        src = (R @ src.T).T + t
        R_total = R @ R_total
        t_total = R @ t_total + t

        erreur = float(np.abs((N * (A - B)).sum(axis=1)).mean())

        if abs(erreur_precedente - erreur) < tolerance:
            break
        erreur_precedente = erreur

    # Qualité finale : part des points bien alignés, et distance moyenne à la ligne
    indices, distances = _plus_proches(src, target)
    bons = distances < seuil_final
    ratio = float(bons.mean())

    if ratio < ratio_min:
        return None

    ecarts = np.abs(
        (normales_target[indices[bons]] * (src[bons] - target[indices[bons]])).sum(axis=1)
    )

    return {
        "rotation": R_total,
        "translation": t_total,
        "erreur": float(ecarts.mean()),
        "ratio": ratio
    }


def icp_multi(source, target, init_theta=0.0, init_t=(0.0, 0.0),
              erreur_ok=0.06, ratio_ok=0.7, ratio_secours=0.6, **kwargs):
    """
    ICP avec plusieurs points de départ.

    L'ICP ne converge que si la rotation entre deux scans est assez petite.
    Quand le LiDAR tourne vite, on essaie plusieurs rotations de départ
    (estimation de vitesse, puis ±8°, ±16°, ... ±60°) et on garde le meilleur
    alignement. On s'arrête dès qu'un résultat est assez bon.
    """
    target = np.asarray(target, dtype=float)

    if len(target) < 10:
        return None

    normales = calculer_normales(target)

    essais = [init_theta]
    for degres in (8, 16, 24, 32, 45, 60):
        for signe in (1, -1):
            essais.append(init_theta + signe * np.radians(degres))

    meilleur = None
    meilleur_score = -np.inf

    for numero, theta0 in enumerate(essais):
        r = icp(source, target, init_theta=theta0, init_t=init_t,
                normales_target=normales, **kwargs)

        if r is None:
            continue

        # Pour les points de départ de secours, on est plus exigeant :
        # une pièce encombrée peut donner de faux alignements "à peu près bons".
        if numero > 0 and r["ratio"] < ratio_secours:
            continue

        score = r["ratio"] - 2.0 * r["erreur"]
        if score > meilleur_score:
            meilleur, meilleur_score = r, score

        if r["erreur"] <= erreur_ok and r["ratio"] >= ratio_ok:
            break

    return meilleur