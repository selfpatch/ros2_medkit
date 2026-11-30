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

# The public selfpatch agent with a start script. The agent image has no shell, and `run` on a
# device that is not paired exits at once; the script waits for the pairing instead.
ARG AGENT_IMAGE=ghcr.io/selfpatch/agent:0.5.0
FROM ${AGENT_IMAGE} AS agent

# The agent binary was built on Debian bookworm.
FROM debian:bookworm-slim
COPY --from=agent /usr/local/bin/selfpatch-agent /usr/local/bin/selfpatch-agent
COPY --from=agent /etc/ssl/certs/ca-certificates.crt /etc/ssl/certs/ca-certificates.crt
COPY agent-entry.sh /usr/local/bin/agent-entry.sh
RUN mkdir -p /data && chown 65532:65532 /data
ENV SELFPATCH_AGENT_STATE=/data
ENV SSL_CERT_FILE=/etc/ssl/certs/ca-certificates.crt
VOLUME /data
USER 65532:65532
ENTRYPOINT ["/usr/local/bin/agent-entry.sh"]
CMD ["run"]
