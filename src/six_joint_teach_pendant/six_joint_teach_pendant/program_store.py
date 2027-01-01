import json

from six_joint_teach_pendant.program_engine import ProgramEngine, ProgramError


class ProgramStore:
    FORMAT_VERSION = 1

    @classmethod
    def save(cls, path, commands):
        validated = ProgramEngine.validate(commands)
        payload = {'version': cls.FORMAT_VERSION, 'commands': validated}
        with open(path, 'w', encoding='utf-8') as output:
            json.dump(payload, output, indent=2)
            output.write('\n')

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as source:
            payload = json.load(source)
        if not isinstance(payload, dict) or payload.get('version') != cls.FORMAT_VERSION:
            raise ProgramError('Unsupported program file format')
        try:
            commands = payload['commands']
        except KeyError as exc:
            raise ProgramError('Program file is missing commands') from exc
        return ProgramEngine.validate(commands)
