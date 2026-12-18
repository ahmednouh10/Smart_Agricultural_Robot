"""Reading of the student's marks. mark_stalks.py asked for joint (stem centre line), edge (stem surface), branch. In 37 of the 38 marked stalks the point called "edge" is
farther from the branch than "joint", and two stalks at one junction share the "edge" point: the two names were clicked the other way round. By definition the surface point
lies between the stem centre and the branch, so the order is taken from the geometry; the mark files stay as the student saved them."""
import math


def stalk_points(s):
    """(point on the stem centre line, point on the stem surface, first branch) of one marked stalk, in the picture's pixels."""
    a, b = s["joint"], s["edge"]; B = s["branch"]
    return (a, b, B) if math.dist(a, B) >= math.dist(b, B) else (b, a, B)
