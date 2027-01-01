"""Bundled decoder behavior with both optional native modules unavailable."""
import builtins
import importlib.util
import io
import json
from pathlib import Path
import types
import unittest
from unittest.mock import patch


FIRMWARE = Path(__file__).resolve().parents[1]


def codec(folder, native_modules=None):
    available = {} if native_modules is None else native_modules
    original = builtins.__import__

    def import_module(name, *args, **kwargs):
        if name in ('json', 'ujson'):
            if name not in available:
                raise ImportError(name)
            return available[name]
        return original(name, *args, **kwargs)

    spec = importlib.util.spec_from_file_location('isolated_jsoncodec', FIRMWARE / folder / 'jsoncodec.py')
    module = importlib.util.module_from_spec(spec)
    with patch('builtins.__import__', side_effect=import_module):
        spec.loader.exec_module(module)
    return module


class JsonCodecTests(unittest.TestCase):
    def setUp(self):
        self.codecs = [codec(folder) for folder in ('Controller', 'Robot')]

    def check(self, text, expected):
        for decoder in self.codecs:
            self.assertEqual(decoder.loads(text), expected)
            self.assertEqual(decoder.load(io.StringIO(text)), expected)

    def test_containers_literals_and_whitespace(self):
        self.check(' \t\r\n{"a":[true,false,null,{},[],{"x":1}],"b":""}\n',
                   {'a': [True, False, None, {}, [], {'x': 1}], 'b': ''})
        for text, expected in [('true', True), ('false', False), ('null', None),
                               ('{}', {}), ('[]', []), ('"hello"', 'hello')]:
            self.check(text, expected)

    def test_string_escapes_and_unicode(self):
        self.check(r'"\"\\\/\b\f\n\r\t"', '"\\/\b\f\n\r\t')
        self.check(r'"\u0000\u00e9\u03A9\uD83D\uDE80"', '\0éΩ🚀')
        self.check('"café 日本 🚀"', 'café 日本 🚀')
        self.check(r'{"\ud800\udc00":"\udbff\udfff"}', {'\U00010000': '\U0010ffff'})

    def test_numbers(self):
        for text in ['0', '-0', '12', '-123', '0.5', '-0.125', '1e3', '1E+3',
                     '-1.25e-2', '123456', '1e-30', '1.23456789E20']:
            with self.subTest(text=text):
                self.check(text, json.loads(text))

    def test_invalid_syntax_and_trailing_junk(self):
        invalid = ['', ' ', 'undefined', 'True', 'False', 'None', 'NaN', 'Infinity',
                   '-Infinity', '+1', '-', '01', '-01', '00.1', '.1', '1.', '1e',
                   '1e+', '1e-', '1e1.2', '--1', '1_000', '0x12', '١',
                   '[', '{', '[1,]', '[,1]', '[1 2]', '{"a":}', '{a:1}',
                   '{"a" 1}', '{"a":1,}', '{"a":1 "b":2}', '{1:2}',
                   'true false', 'nullx', '{}[]', '[]x', '"ok" junk',
                   '\ufeff{}', '\v{}', '{}\f', '//comment\n{}',
                   "__import__('os').system('false')", '{"a": (1,2)}']
        for decoder in self.codecs:
            for text in invalid:
                with self.subTest(text=text):
                    with self.assertRaises(ValueError):
                        decoder.loads(text)

    def test_malformed_strings_and_surrogates(self):
        invalid = ['"', '"unterminated', '"trailing\\', r'"\x00"', r'"\q"',
                   r'"\u123"', r'"\uZZZZ"', r'"\u+123"', r'"\ud800"',
                   r'"\udc00"', r'"\ud800x"', r'"\ud800\u0041"',
                   r'"\ud800\ud800"', r'"\udc00\ud800"', '"\ud800"']
        invalid += ['"a' + chr(code) + 'b"' for code in range(32)]
        for decoder in self.codecs:
            for text in invalid:
                with self.subTest(text=repr(text)):
                    with self.assertRaises(ValueError):
                        decoder.loads(text)

    def test_input_type(self):
        for decoder in self.codecs:
            for value in [None, b'{}', {}, 12]:
                with self.assertRaises(TypeError):
                    decoder.loads(value)

    def test_examples_match_host_decoder(self):
        for path in (FIRMWARE / 'examples').rglob('*.json'):
            text = path.read_text()
            with self.subTest(path=path):
                self.check(text, json.loads(text))

    def test_native_json_preferred_and_ujson_supported(self):
        for folder in ('Controller', 'Robot'):
            for name in ('json', 'ujson'):
                calls = []
                native = types.SimpleNamespace(loads=lambda text: calls.append(text) or {'native': True})
                available = {name: native}
                if name == 'json':
                    available['ujson'] = types.SimpleNamespace()
                decoder = codec(folder, available)
                self.assertEqual(decoder.loads('{}'), {'native': True})
                self.assertEqual(decoder.load(io.StringIO('[]')), {'native': True})
                self.assertEqual(calls, ['{}', '[]'])


if __name__ == '__main__':
    unittest.main()
