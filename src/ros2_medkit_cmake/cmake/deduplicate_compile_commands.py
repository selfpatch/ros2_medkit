#!/usr/bin/env python3
# Copyright 2026 Daniel Foth
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Create a clang-tidy compilation database with one command per source."""

import argparse
import json
import os
from pathlib import Path


def main():
    """Keep the first command for each source without changing the input."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()

    try:
        entries = json.loads(args.source.read_text(encoding='utf-8'))
        if not isinstance(entries, list) or not entries:
            raise ValueError('expected a non-empty compilation database array')
        if args.source.resolve() == args.destination.resolve():
            raise ValueError('source and destination must be different files')

        seen = set()
        unique = []
        for entry in entries:
            # Relative file paths are interpreted against the entry's working
            # directory, not against the location of the database.
            source = os.path.normpath(os.path.join(entry['directory'], entry['file']))
            if source not in seen:
                seen.add(source)
                unique.append(entry)

        args.destination.parent.mkdir(parents=True, exist_ok=True)
        args.destination.write_text(json.dumps(unique, indent=2) + '\n', encoding='utf-8')
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(f'cannot prepare compilation database {args.source}: {exc}')

    print(f'Deduplicated {len(entries)} compile commands to {len(unique)} unique sources')


if __name__ == '__main__':
    main()
