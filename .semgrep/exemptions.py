# Fixtures for exemptions.yml (CI runs it with --disable-nosem).
import time


def no_reason():
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep: medkit-test-sleep
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep: medkit-test-sleep --
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosem
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosem: medkit-test-sleep
    # ruleid: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep -- x
    # ok: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosemgrep: medkit-test-sleep -- paces the fake
    # ok: medkit-test-exemption-without-reason
    time.sleep(0.1)  # nosem: medkit-test-sleep -- paces the fake
