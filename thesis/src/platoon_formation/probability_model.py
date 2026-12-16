def calculate_inclusion_probability(n, p0=0.8, q=0.7):
    """
    Calculate the inclusion probability for the nth
    ambiguous, unconnected HDV considered for the current platoon.

    P(n) = p0 * q^n

    n counts previously accepted ambiguous unconnected HDVs.
    """

    if n < 0:
        raise ValueError("n must be non-negative")

    if not 0 <= p0 <= 1:
        raise ValueError("p0 must be in [0, 1]")

    if not 0 <= q <= 1:
        raise ValueError("q must be in [0, 1]")

    return p0 * (q ** n)
