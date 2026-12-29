"""NTC Vishay NTCLE100E3103 (10k, B25/85 = 3977, materiale A): coefficienti dal datasheet, tabella 9."""
from math import exp


def rntc(t_c, r25=10e3, db=0.0):
    """Resistenza in ohm; db = errore relativo su B."""
    k = t_c + 273.15
    r = r25 * exp(-14.6337 + 4791.842 / k - 115334 / k ** 2 - 3.730535e6 / k ** 3)
    return r * exp(3977 * db * (1 / k - 1 / 298.15))
