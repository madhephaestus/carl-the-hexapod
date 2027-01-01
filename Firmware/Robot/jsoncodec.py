"""Configuration JSON; native decoder when available, bundled on stock micro:bit."""
try:
    import json as _native
except ImportError:
    try:
        import ujson as _native
    except ImportError:
        _native = None


class _Decoder:
    def __init__(self, text):
        self.text = text
        self.pos = 0

    def fail(self):
        raise ValueError('Invalid JSON at position %d' % self.pos)

    def peek(self):
        return self.text[self.pos:self.pos + 1]

    def whitespace(self):
        while self.peek() and self.peek() in ' \t\r\n':
            self.pos += 1

    def take(self, token):
        if self.text[self.pos:self.pos + len(token)] != token:
            self.fail()
        self.pos += len(token)

    def hex4(self):
        digits = self.text[self.pos:self.pos + 4]
        if len(digits) != 4:
            self.fail()
        for digit in digits:
            if digit not in '0123456789abcdefABCDEF':
                self.fail()
        self.pos += 4
        return int(digits, 16)

    def string(self):
        self.take('"')
        parts = []
        while True:
            char = self.peek()
            self.pos += 1
            if not char or ord(char) < 32:
                self.fail()
            if char == '"':
                return ''.join(parts)
            if char == '\\':
                char = self.peek()
                self.pos += 1
                if char == 'u':
                    code = self.hex4()
                    if 0xd800 <= code <= 0xdbff:
                        self.take('\\u')
                        low = self.hex4()
                        if not 0xdc00 <= low <= 0xdfff:
                            self.fail()
                        code = 0x10000 + ((code - 0xd800) << 10) + low - 0xdc00
                    elif 0xdc00 <= code <= 0xdfff:
                        self.fail()
                    char = chr(code)
                else:
                    escapes = {'"': '"', '\\': '\\', '/': '/', 'b': '\b',
                               'f': '\f', 'n': '\n', 'r': '\r', 't': '\t'}
                    if char not in escapes:
                        self.fail()
                    char = escapes[char]
            elif 0xd800 <= ord(char) <= 0xdfff:
                self.fail()
            parts.append(char)

    def digits(self):
        start = self.pos
        while self.peek() and self.peek() in '0123456789':
            self.pos += 1
        if self.pos == start:
            self.fail()

    def number(self):
        start = self.pos
        if self.peek() == '-':
            self.pos += 1
        if self.peek() == '0':
            self.pos += 1
        else:
            self.digits()
        fractional = False
        if self.peek() == '.':
            fractional = True
            self.pos += 1
            self.digits()
        if self.peek() and self.peek() in 'eE':
            fractional = True
            self.pos += 1
            if self.peek() and self.peek() in '+-':
                self.pos += 1
            self.digits()
        text = self.text[start:self.pos]
        return float(text) if fractional else int(text)

    def value(self):
        self.whitespace()
        char = self.peek()
        if char == '"':
            return self.string()
        if char == '{' or char == '[':
            self.pos += 1
            obj = char == '{'
            result = {} if obj else []
            end = '}' if obj else ']'
            self.whitespace()
            if self.peek() == end:
                self.pos += 1
                return result
            while True:
                self.whitespace()
                if obj:
                    key = self.string()
                    self.whitespace()
                    self.take(':')
                    result[key] = self.value()
                else:
                    result.append(self.value())
                self.whitespace()
                if self.peek() == end:
                    self.pos += 1
                    return result
                self.take(',')
        for token, value in (('true', True), ('false', False), ('null', None)):
            if char == token[0]:
                self.take(token)
                return value
        if char and char in '-0123456789':
            return self.number()
        self.fail()


def loads(text):
    if not isinstance(text, str):
        raise TypeError('JSON input must be a string')
    if _native is not None:
        return _native.loads(text)
    decoder = _Decoder(text)
    result = decoder.value()
    decoder.whitespace()
    if decoder.pos != len(text):
        decoder.fail()
    return result


def load(stream):
    return loads(stream.read())
