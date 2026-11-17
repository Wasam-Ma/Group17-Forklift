"""Shared navigation stages and startup-only configuration rules."""
from rcl_interfaces.msg import SetParametersResult

NAVIGATION_STATES = ('NAVIGATE', 'TRANSPORT', 'TRANSPORT_REQUESTED')
LOADED_STATES = ('TRANSPORT', 'TRANSPORT_REQUESTED')


def startup_only_parameters(names):
    """Prevent accepted ROS parameter changes that leave cached objects stale."""
    names = frozenset(names)

    def reject(parameters):
        changed = sorted(p.name for p in parameters if p.name in names)
        if changed:
            return SetParametersResult(successful=False, reason=(
                'Startup-only navigation configuration: '+', '.join(changed)+
                '. Stop, confirm stationary feedback, release and relaunch navigation.'))
        return SetParametersResult(successful=True)
    return reject
