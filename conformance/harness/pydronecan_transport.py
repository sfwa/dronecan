#!/usr/bin/env python3
"""Transport harness for pydronecan.

Usage: pydronecan_transport.py <pydronecan dir> <transport.json> <out.json>

TX: builds a dronecan.transport.Transfer with the raw payload and calls to_frames().
RX: repeats dronecan.node.Node._recv_frame: TransferManager.receive_frame, then
Transfer.from_frames (an exception drops the transfer), then the node's
destination filter for service transfers.
"""

import json
import struct
import sys


def main():
    pydronecan_dir, vectors_path, out_path = sys.argv[1:4]
    sys.path.insert(0, pydronecan_dir)
    import dronecan
    from dronecan import transport
    from dronecan.dsdl import common

    with open(vectors_path) as f:
        vectors = json.load(f)
    local = vectors['local_node_id']
    results = {}

    for case in vectors['cases']:
        if case['kind'] == 'tx':
            t = case['transfer']
            try:
                tr = transport.Transfer(transfer_id=t['tid'], source_node_id=t['src'],
                                        dest_node_id=t['dst'], transfer_priority=t['prio'],
                                        request_not_response=t['kind'] == 'request',
                                        service_not_message=t['kind'] != 'message',
                                        discriminator=0x155 if t['src'] == 0 else None,
                                        canfd=t['fd'])
                tr.payload = bytearray.fromhex(t['payload'])
                tr.data_type_id = t['dtid']
                sig = int(t['signature'], 16)
                tr.data_type_signature = sig
                tr.data_type_crc = common.crc16_from_bytes(struct.pack('<Q', sig))
                frames = [{'id': '%08X' % f.message_id, 'data': bytes(f.bytes).hex().upper(), 'fd': bool(f.canfd)}
                          for f in tr.to_frames()]
                results[case['id']] = {'status': 'ok', 'frames': frames}
            except Exception as ex:  # noqa: BLE001
                results[case['id']] = {'status': 'error', 'detail': '%s: %s' % (type(ex).__name__, ex)}
            continue

        manager = transport.TransferManager()
        delivered = []
        notes = []
        for fr in case['frames']:
            frame = transport.Frame(int(fr['id'], 16), bytearray.fromhex(fr['data']),
                                    fr['t_us'] / 1e6, fr['t_us'] / 1e6, fr['fd'])
            frames = manager.receive_frame(frame)
            if not frames:
                continue
            tr = transport.Transfer()
            try:
                tr.from_frames(frames)
            except Exception as ex:  # noqa: BLE001
                notes.append('dropped: %s: %s' % (type(ex).__name__, ex))
                continue
            if tr.service_not_message and tr.dest_node_id != local:
                continue
            raw = b''.join(bytes(f.bytes[:-1]) for f in frames)
            if len(frames) > 1:
                raw = raw[2:]
            kind = 'message' if not tr.service_not_message else ('request' if tr.request_not_response else 'response')
            delivered.append({'kind': kind, 'dtid': tr.data_type_id, 'src': tr.source_node_id or 0,
                              'tid': tr.transfer_id, 'payload': raw.hex().upper()})
        results[case['id']] = {'status': 'ok', 'delivered': delivered, 'notes': notes}

    with open(out_path, 'w') as f:
        json.dump({'implementation': 'pydronecan', 'cases': results}, f, indent=1)


if __name__ == '__main__':
    main()
