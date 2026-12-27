"""Match a serial adapter to the complete roles present on it."""
import logging
from collections import defaultdict


def bus_roles(bus):
    return {name: joints for name, joints in bus.items() if name != "enforce_all"}


def expected_ids(bus):
    roles = bus_roles(bus)
    ids = [spec["id"] for joints in roles.values() for spec in joints.values()]
    if not ids or len(ids) != len(set(ids)):
        raise ValueError("Each physical bus needs unique motor IDs across all its roles")
    return frozenset(ids)


def matching_roles(bus, ids):
    roles = bus_roles(bus)
    if bus.get("enforce_all", False):
        return roles if expected_ids(roles) == set(ids) else {}
    present = {role: joints for role, joints in roles.items()
               if all(spec["id"] in ids for spec in joints.values())}
    # Every detected ID must belong to a complete role on this adapter.
    return present if present and expected_ids(present) == set(ids) else {}


def match_ports(layout, found, required_role=None):
    candidates = defaultdict(list)
    for port, ids in found.items():
        matches = {}
        for name, roles in layout.items():
            present = matching_roles(roles, ids)
            if present and (not required_role or required_role in present):
                matches[name] = present
        if len(matches) == 1:
            name, present = matches.popitem()
            candidates[name].append((port, present))
        elif matches:
            logging.warning("Ambiguous bus on %s. Specify --bus-config.", port)
    result = {}
    for name, options in candidates.items():
        if len(options) == 1:
            result[name] = options[0]
        else:
            logging.warning("Multiple ports match %s. Specify --port.", name)
    return result
