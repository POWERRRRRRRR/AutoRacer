"""Coordinate admissibility depends on localization mode, not indoor/outdoor."""
import json
from pathlib import Path
import yaml

GEOGRAPHIC_PROJECTORS = {'LocalCartesian', 'LocalCartesianUTM', 'MGRS', 'TransverseMercator'}


def validate_map_coordinates(map_path, localization_mode=None):
    root = Path(map_path)
    if root.is_file():
        root = root.parent
    projector = yaml.safe_load((root/'map_projector_info.yaml').read_text())
    contract = json.loads((root/'input_contract.json').read_text())
    kind = projector.get('projector_type')
    if kind != contract.get('projector', {}).get('projector_type'):
        raise ValueError('map projector sidecar and input contract disagree')
    if localization_mode not in (None, 'ndt_only', 'ndt_gnss_init', 'ndt_gnss_fusion'):
        raise ValueError('invalid localization mode')
    if kind == 'Local':
        reference = contract.get('coordinate_reference', {})
        if (reference.get('type') != 'local_metric' or reference.get('frame') != 'map'
                or reference.get('georeferenced') is not False
                or contract.get('allowed_localization_modes') != ['ndt_only']
                or 'map_origin' in projector or 'map_origin' in contract.get('projector', {})):
            raise ValueError('Local map requires an explicit non-geographic NDT-only contract')
        if localization_mode not in (None, 'ndt_only'):
            raise ValueError('Local map supports ndt_only; GNSS requires measured geographic alignment')
    elif kind not in GEOGRAPHIC_PROJECTORS:
        raise ValueError('unsupported map projector: ' + str(kind))
    return kind
