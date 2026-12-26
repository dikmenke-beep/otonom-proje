"""Offline counterexamples for the accepted native lease/request interface.

This is a model of the handoff ordering in ColumnCoordinator::PreUpdate.
It cannot grant a lease, publish a request, or start a simulation.
"""
from dataclasses import dataclass
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


@dataclass
class Poll:
    last_id: int = 0

    def request(self, cached_lease, command_id, action='outbound'):
        if command_id <= self.last_id:
            return 'ignored_duplicate'
        self.last_id = command_id
        return 'dispatch' if cached_lease or action == 'brake' else 'adapter_lease_expired'


def observation_reason(leased, native_fault):
    return native_fault if leased else 'adapter_lease_expired'


def audit():
    outage = json.loads((ROOT/'phase4e6_evidence'/'stationary-stress'/'frame-outage.json').read_text())
    fault = json.loads((ROOT/'phase4e2_evidence'/'heartbeat-fault'/'gate-summary.json').read_text())
    supervisor = outage['supervisor_wall_ns']
    heartbeat = outage['heartbeat']
    elapsed = (supervisor-heartbeat['last_valid']['validated_wall_ns'])/1e9

    # Before revocation the native tick sampled a valid lease. After
    # revocation that same tick can still read and dispatch a request.
    racing = Poll(last_id=9)
    revocation_race = racing.request(cached_lease=True, command_id=10)

    # The seal is not an epoch. Reading an expired lease rejects a request
    # seen in that poll and consumes its sequence, but a delayed request
    # with a new ID is not bound to the generation that created it.
    poll = Poll(last_id=9)
    while_expired = poll.request(False, 10)
    duplicate_after_renewal = poll.request(True, 10)
    delayed_after_renewal = poll.request(True, 11)

    return dict(
        conditional_continuation_ready=False,
        mode_policy_implemented=False,
        probe_kind='Offline interface model; not a live native fault injection',
        replay=dict(outage_age_wall_s=elapsed, fails_existing_500ms_gate=elapsed>.5,
                    historical_match_failure=heartbeat['reason'],
                    archived_observed_states=heartbeat['states'],
                    positive_fence_proof_available=False),
        results=dict(cached_valid_lease_allows_dispatch_path_after_revocation=revocation_race=='dispatch',
                     expired_sample_rejects_request=while_expired=='adapter_lease_expired',
                     consumed_id_cannot_replay=duplicate_after_renewal=='ignored_duplicate',
                     delayed_higher_unseen_id_has_no_epoch_check=delayed_after_renewal=='dispatch',
                     expired_lease_masks_native_health=observation_reason(False,'stale_pose')==
                                                      observation_reason(False,'')),
        inherited_braking=dict(passed=fault['passed'], evidence='Phase 4E.2 heartbeat-fault'),
    )


if __name__=='__main__':
    result=audit()
    Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    assert all(result['results'].values()) and result['inherited_braking']['passed']
    assert result['replay']['fails_existing_500ms_gate']
