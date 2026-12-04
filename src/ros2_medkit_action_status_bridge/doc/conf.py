# Copyright 2026 bburda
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

"""Sphinx settings that rosdoc2 applies on top of its own configuration."""

import logging


def _not_duplicate_declaration(record):
    return not record.getMessage().startswith('Duplicate C++ declaration')


# Exhale documents a nested type on its own page and again on the page of the enclosing class.
# Sphinx before 8.2 gives this warning no type, so suppress_warnings cannot drop it.
logging.getLogger('sphinx.sphinx.domains.cpp').addFilter(_not_duplicate_declaration)

# Docutils drops an included line longer than its line length limit, and a minified tree view
# puts the whole class or file hierarchy on one line.
exhale_args = {'minifyTreeView': False}

# MyST before 5 resolves a link to a heading of the same page only with heading anchors.
myst_heading_anchors = 3
