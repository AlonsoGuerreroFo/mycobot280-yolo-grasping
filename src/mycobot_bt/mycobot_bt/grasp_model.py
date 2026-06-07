import numpy as np


class CzLinearCorrectionModel:
    """Predice delta_X desde cz (profundidad del objeto); delta_Y y delta_Z son 0.

    Interface compatible con sklearn: predict(X) donde X tiene forma (n, 5)
    [cx, cy, cz, bbox_w, bbox_h]. Solo usa el índice 2 (cz).
    """

    def __init__(self, lr_x):
        self.lr_x = lr_x  # LinearRegression ajustado en cz → delta_x

    def predict(self, X):
        X = np.asarray(X)
        cz = X[:, 2:3]
        dx = self.lr_x.predict(cz)
        return np.column_stack([dx, np.zeros_like(dx), np.zeros_like(dx)])
