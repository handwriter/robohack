from pathlib import Path
import sys


def main(package: Path, header: Path):
    sys.path.insert(0, str(package))
    from go1_locomotion.policy import decode, load_weights

    weights = load_weights(package / 'policy' / 't3_weights.json')
    parameters = ',\n  '.join(repr(float(value)) for value in decode(weights))
    header.write_text(
        '#pragma once\n'
        '#include "walking_policy.hpp"\n\n'
        'namespace go1_hardware {\n'
        'inline constexpr go1_locomotion::PolicyParameters T3_CHECKPOINT{\n'
        f'  {parameters}\n'
        '};\n'
        '}\n',
        encoding='utf-8',
    )


if __name__ == '__main__':
    main(Path(sys.argv[1]), Path(sys.argv[2]))
