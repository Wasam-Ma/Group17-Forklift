import math
from mdp_keran.tracking import command


def test_rotate_before_forward():
    v,w,done=command(0,0,math.pi,(1,0),0.12,0.5,0.08,0.35)
    assert v==0 and abs(w)<=0.5 and not done


def test_goal_stop():
    assert command(0,0,0,(0.01,0),0.12,0.5,0.08,0.35)==(0.0,0.0,True)


def test_forward_limit():
    v,w,done=command(0,0,0,(10,0),0.12,0.5,0.08,0.35)
    assert 0<v<=0.12 and w==0 and not done
