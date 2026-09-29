import numpy as np
from TerrainMap.unityTerrainController import UnityTerrainController

try:
    from skimage.morphology import extrema
except ModuleNotFoundError:
    extrema = None

theta = 1000
delta_r = 95.5
m = 0.5
controller = UnityTerrainController()

def _select_peak(x, y, z, h=10, maxima_mask=None):
    """Return the actual highest H-maximum pixel, with a global-max fallback."""
    x = np.asarray(x)
    y = np.asarray(y)
    z = np.asarray(z)
    if z.shape != (len(y), len(x)) or z.size == 0:
        raise ValueError("Terrain coordinates and height grid have inconsistent shapes")

    if maxima_mask is None:
        if extrema is None:
            raise RuntimeError("scikit-image is required for H-maxima peak detection")
        maxima = extrema.h_maxima(z, h)
    else:
        maxima = np.asarray(maxima_mask, dtype=bool)
        if maxima.shape != z.shape:
            raise ValueError("H-maxima mask and height grid have inconsistent shapes")
    candidates = np.argwhere(maxima)
    if candidates.size == 0:
        row, col = np.unravel_index(np.nanargmax(z), z.shape)
    else:
        values = z[candidates[:, 0], candidates[:, 1]]
        row, col = candidates[np.nanargmax(values)]

    return np.array([x[col], y[row], z[row, col]], dtype=float)


def _height_below_vehicle(r, x, y, z):
    col = int(np.argmin(np.abs(np.asarray(x) - r[0])))
    row = int(np.argmin(np.abs(np.asarray(y) - r[1])))
    return float(z[row, col])


def barriers(r, rf, highest, rho_last, t_last, t, terrain_height_last=None):
    rho = np.zeros((3,))

    if np.linalg.norm(r-rf) < theta:
        delta_t = 0.05
    else:
        delta_t = 0.1
        
    if abs(t-t_last) >= delta_t or t == 0.0:
        
        t_last = t

        temp = r.tolist()
        response = controller.move_and_export(temp[0],temp[2],temp[1])
        terrain_data = controller.load_terrain_data(response["data_file"])
        x,y,z = terrain_data['x'], terrain_data['y'], terrain_data['z']

        r_peak = _select_peak(x, y, z)
        terrain_height = _height_below_vehicle(r, x, y, z)

        if r[2] - highest[2] > delta_r:
            rho[2] = highest[2] + delta_r
            b = highest
        else:
            rho[2] = r_peak[2] + delta_r
            b = r_peak

        for coord in range(2):
            if b[coord] > rf[coord]:
                i = ((b[coord] - rf[coord])**m)/(b[2] - rf[2])
                j = ((b[coord] - rf[coord])**m) - i*b[2]
                k = rf[2]
                rho[coord] = ((i*r[2] + j)**(1/m)) + k
            elif b[coord] < rf[coord]:
                p = ((-b[coord] + rf[coord])**m)/(b[2] - rf[2])
                q = ((-b[coord] + rf[coord])**m) - p*b[2]
                T = -rf[2]
                rho[coord] = -(((p*r[2] + q)**(1/m)) + T)
            else:
                rho[coord] = np.inf



        return rho.reshape(3,), t_last, terrain_height
    
    else:

        rho = rho_last

        return rho.reshape(3,), t_last, terrain_height_last

        
    
# r = np.array([340,350,500])
# v = np.array([0,0,0])
# rf = np.array([0,0,0])
# t = 0.0
# highest = np.array([0,0,0])
# t_last = 0.0

# barriers(r,v,rf,t,highest,t_last)
# pass
