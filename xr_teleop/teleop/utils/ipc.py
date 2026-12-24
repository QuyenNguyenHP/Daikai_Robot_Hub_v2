import zmq
import time
import threading
import logging_mp
logger_mp = logging_mp.getLogger(__name__)

"""
IPC between Robot Hub (backend/features/teleoperation/service.py) and the teleop process.

Requests (REQ -> REP, ipc://@xr_teleoperate_data.ipc):
    {"reqid": <unique id>, "cmd": "CMD_START"}   start tracking
    {"reqid": <unique id>, "cmd": "CMD_STOP"}    exit (arms go home)
    {"reqid": <unique id>, "cmd": "CMD_GRIPPER", "side": "left"|"right",
     "action": "status"|"move", "position": <servo position, move only>}
Reply:
    {"repid": <reqid>, "status": "ok", "msg": "ok"}
    {"repid": <reqid>, "status": "ok", "msg": "ok", "data": {...}}   CMD_GRIPPER
    {"repid": <reqid> | 0 | 1, "status": "error", "msg": "..."}   0: no reqid, 1: internal error

Heartbeat (PUB, ipc://@xr_teleoperate_hb.ipc): {"START": bool, "STOP": bool, "READY": bool}
"""


class IPC_Server:
    """
    Inter - Process Communication Server:
    - Handle data via REP
    - Publish heartbeat via PUB, Heartbeat state is provided by external callback get_state()
    """
    # Mapping table for on_press keys
    cmd_map = {
        "CMD_START": "r",          # launch
        "CMD_STOP": "q",           # exit
    }

    def __init__(self, on_press=None, get_state=None, hb_fps=10.0, on_request=None):
        """
        Args:
            on_press   : callback(cmd:str), called for every command in cmd_map
            get_state  : callback() -> dict, provides current heartbeat state
            hb_fps     : heartbeat publish frequency
            on_request : optional callback(msg:dict) -> dict for commands outside
                         cmd_map (e.g. CMD_GRIPPER); its result is the reply "data".
                         An exception becomes an error reply with its message.
        """
        if callable(on_press):
            self.on_press = on_press
        else:
            raise ValueError("[IPC_Server] on_press callback function must be provided")

        if callable(get_state):
            self.get_state = get_state
        else:
            raise ValueError("[IPC_Server] get_state callback function must be provided")
        self.on_request = on_request if callable(on_request) else None
        self._hb_interval = 1.0 / float(hb_fps)
        self._running = True
        self._data_loop_thread = None
        self._hb_loop_thread = None

        self.ctx = zmq.Context.instance()
        self.rep_socket = self.ctx.socket(zmq.REP)
        self.rep_socket.bind("ipc://@xr_teleoperate_data.ipc")
        logger_mp.info("[IPC_Server] Listening to Data at ipc://@xr_teleoperate_data.ipc")

        # heartbeat IPC (PUB/SUB)
        self.pub_socket = self.ctx.socket(zmq.PUB)
        self.pub_socket.bind("ipc://@xr_teleoperate_hb.ipc")
        logger_mp.info("[IPC_Server] Publishing HeartBeat at ipc://@xr_teleoperate_hb.ipc")

    def _data_loop(self):
        """
        Listen for REQ/REP commands and optional info.
        """
        poller = zmq.Poller()
        poller.register(self.rep_socket, zmq.POLLIN)
        while self._running:
            try:
                socks = dict(poller.poll(20))
                if self.rep_socket in socks:
                    msg = self.rep_socket.recv_json()
                    reply = self._handle_message(msg)
                    try:
                        self.rep_socket.send_json(reply)
                    except Exception as e:
                        logger_mp.error(f"[IPC_Server] Failed to send reply: {e}")
                    finally:
                        logger_mp.debug(f"[IPC_Server] DATA recv: {msg} -> rep: {reply}")
            except zmq.error.ContextTerminated:
                break
            except Exception as e:
                logger_mp.error(f"[IPC_Server] Data loop exception: {e}")

    def _hb_loop(self):
        """Publish heartbeat periodically""" 
        while self._running:
            start_time = time.monotonic()
            try:
                state = dict(self.get_state() or {})
                self.pub_socket.send_json(state)
                logger_mp.debug(f"[IPC_Server] HB pub: {state}")
            except Exception as e:
                logger_mp.error(f"[IPC_Server] HeartBeat loop exception: {e}")
            elapsed = time.monotonic() - start_time
            if elapsed < self._hb_interval:
                time.sleep(self._hb_interval - elapsed)

    def _handle_message(self, msg: dict) -> dict:
        """Process message and return reply"""
        try:
            # validate reqid
            reqid = msg.get("reqid", None)
            if not reqid:
                return {"repid": 0, "status": "error", "msg": "reqid not provided"}

            # validate cmd
            cmd = msg.get("cmd", None)
            if not cmd:
                return {"repid": reqid, "status": "error", "msg": "cmd not provided"}

            # commands with a payload and a data reply
            if cmd not in self.cmd_map and self.on_request is not None:
                try:
                    data = self.on_request(msg)
                except Exception as e:
                    return {"repid": reqid, "status": "error", "msg": str(e)}
                return {"repid": reqid, "status": "ok", "msg": "ok", "data": data}

            # unsupported cmd
            if cmd not in self.cmd_map:
                return {"repid": reqid, "status": "error", "msg": f"cmd not supported: {cmd}"}
                    
            # supported cmd path
            self.on_press(self.cmd_map[cmd])
            return {"repid": reqid, "status": "ok", "msg": "ok"}

        except Exception as e:
            return {"repid": 1, "status": "error", "msg": str(e)}
        
    # ---------------------------
    # Public API
    # ---------------------------
    def start(self):
        """Start both data loop and heartbeat loop"""
        self._data_loop_thread = threading.Thread(target=self._data_loop, daemon=True)
        self._data_loop_thread.start()
        self._hb_loop_thread = threading.Thread(target=self._hb_loop, daemon=True)
        self._hb_loop_thread.start()

    def stop(self):
        """Stop server"""
        self._running = False
        if self._data_loop_thread:
            self._data_loop_thread.join(timeout=1.0)
        if self._hb_loop_thread:
            self._hb_loop_thread.join(timeout=1.0)
        try:
            self.rep_socket.setsockopt(zmq.LINGER, 0)
            self.rep_socket.close()
        except Exception:
            pass
        try:
            self.pub_socket.setsockopt(zmq.LINGER, 0)
            self.pub_socket.close()
        except Exception:
            pass
        try:
            self.ctx.term()
        except Exception:
            pass
