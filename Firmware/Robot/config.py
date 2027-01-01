"""Board-local configuration validation for the WuKong receiver."""
import jsoncodec as json


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or (value != value or abs(value) == float('inf')):
        raise ValueError("Expected finite number")
    return value

# Reserve the header and ten four-byte channel commands;
MAX_ID_BYTES = (251 - 6 - 40) // 2


def integer(value, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError('Integer outside range')
    return value


def identifier(value):
    if not isinstance(value, str) or not 1 <= len(value.encode('utf-8')) <= MAX_ID_BYTES:
        raise ValueError('ID must be 1..%d UTF-8 bytes' % MAX_ID_BYTES)
    return value


def validate_radio(config):
    integer(config['group'], 0, 255)
    integer(config['channel'], 0, 83)


def validate_receiver(config):
    integer(config['schema_version'], 1, 1)
    integer(config['servo_count'], 8, 8)
    board = identifier(config['board'])
    identifier(config['robot'])
    validate_radio(config['radio'])
    ports = set()
    for link in config['links']:
        if link['board'] != board or link['kind'] not in ('revolute', 'prismatic', 'motor'):
            raise ValueError('Unknown board or link kind')
        motor = link['kind'] == 'motor'
        channel = integer(link['channel'], 0, 1 if motor else 7)
        port = (motor, channel)
        if port in ports:
            raise ValueError('Duplicate hardware channel')
        ports.add(port)
        lower, upper = number(link['lower']), number(link['upper'])
        low, high = (-100, 100) if motor else (0, 180)
        if not low <= lower <= upper <= high:
            raise ValueError('Limits exceed hardware range')
    return config


def load(path, inline_json=None):
    try:
        with open(path) as stream:
            return json.load(stream)
    except OSError:
        if inline_json is None:
            raise ValueError('Missing config file: ' + path)
        return json.loads(inline_json)
