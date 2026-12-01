Benchmarks
==========

This tutorial shows how to measure what ros2_medkit costs on a robot of your size:
the memory and CPU of the gateway and the fault manager, the delay they add to
time-critical threads, the HTTP clients the gateway serves, the cost of a burst of
faults with recordings, and whether memory grows over a long run.

The benchmark harness lives in the ``benchmarks/`` folder of the repository. It builds the
gateway and the fault manager from your checkout into a Docker image, runs them against a
generated ROS 2 graph of the size you set, and writes a report.

.. contents:: Table of Contents
   :local:
   :depth: 2

Quick run
---------

You need Docker with Compose v2 and Python 3.10 or newer. From the repository root:

.. code-block:: bash

   python3 -m venv .venv && source .venv/bin/activate
   pip install -r benchmarks/requirements.txt
   python -m benchmarks.benchmark quick

The first run builds the benchmark image from your tree, which takes a while. ``quick`` then
runs a short set of lanes and writes ``benchmarks/results/<timestamp>/report.md``, with four
tables: memory and CPU of the gateway and the fault manager at 10 to 200 nodes and at 2 to 20
topics per node (with a second column for the standing cost of MCAP recording), latency under
request load, fault bursts of 1, 4 and 16 faults, and the delay of time-critical nodes. Each
table has its method line and the host it was measured on. It takes about 30 minutes on an idle
machine.

Describe your robot
-------------------

The graph is synthetic. Give it the size of your robot with ``--entities`` (nodes),
``--topics-per-node``, ``--services-per-node``, ``--params-per-node``, ``--msg-types`` and
``--msg-rate-hz``, or take a preset named by its node count: ``nodes10``, ``nodes50``,
``nodes100`` or ``nodes200``. An explicit option overrides the preset. ``quick`` sets its own sizes.

Other lanes
-----------

``quick`` runs short versions of the ``scaling``, ``footprint``, ``load``, ``fault``, ``disk``
and ``jitter`` lanes. Each lane also runs alone with longer durations. The ``sweep``, ``heap``
and ``memcheck`` lanes show which gateway setting costs the most and where the heap grows; run
``heap`` for 30 minutes or more to check memory over a long run. ``compare`` and
``update-baseline`` compare a run with a baseline you made on the same host.

The full description of every lane, the method behind the numbers and the baseline workflow
is in ``benchmarks/README.md``.
