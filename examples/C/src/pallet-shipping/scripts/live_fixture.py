"""Run one private copy of the paper's Auth101 fixture and audit its local requests."""
from contextlib import ExitStack, contextmanager
import hashlib
import json
import os
from pathlib import Path
from queue import Empty, Queue
import shutil
import socket
import socketserver
import subprocess
import sys
import tempfile
from threading import Thread
import time


def stop_process(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
    for stream in (proc.stdin, proc.stdout):
        if stream:
            stream.close()


def management_event(events, marker):
    end = time.monotonic() + 10
    while time.monotonic() < end:
        try:
            line = events.get(timeout=max(.01, end - time.monotonic()))
        except Empty:
            break
        if line.startswith("IOTAUTH_ERROR"):
            raise RuntimeError("Node0 reported an authority error.")
        if line.startswith(marker):
            return line[len(marker):].strip()
    raise RuntimeError("No Node0 acknowledgement for " + marker)


class Fixture:
    def __init__(self, manager, events, ctx, protocol_error):
        self.manager = manager
        self.events = events
        self.ctx = ctx
        self.protocol_error = protocol_error
        self.job = 0
        self.can_revoke = False
        self.granted = False
        self.requests = []
        self.seen = set()

    def change(self, grant):
        command = "delegateAuthority Node1 ResourceA 1*hour 10*min 1*min" if grant else "revoke Node1 ResourceA"
        expected = "DelegationGrant" if grant else "DelegationRevoke"
        self.manager.stdin.write(command + "\n")
        self.manager.stdin.flush()
        ack = json.loads(management_event(self.events, "IOTAUTH_PRIVILEGE "))
        if ack["communicationPolicy"]["action"] != expected:
            raise RuntimeError("Unexpected privilege acknowledgement.")
        self.granted = grant

    def begin(self, job, can_revoke):
        if not self.granted:
            self.change(True)
        self.job = job
        self.can_revoke = can_revoke
        self.seen = set()

    def exchange(self, job, ordinal, op):
        if job != self.job or ordinal in self.seen:
            raise ValueError("Unmatched job or duplicate request.")
        if (op, ordinal) not in {("CHECK", 0), ("CHECK", 1), ("REVOKE", 2)}:
            raise ValueError("Unexpected request.")
        if ordinal and 0 not in self.seen:
            raise ValueError("Job setup must precede this operation.")
        self.seen.add(ordinal)
        if op == "REVOKE":
            if not self.can_revoke:
                raise ValueError("No revocation scheduled for this job.")
            self.change(False)
            verdict = 1
        else:
            try:
                keys = self.ctx.request_session_keys(purpose={"group": "ResourceA"}, count=1, timeout=1.0)
                if len(keys) != 1:
                    raise RuntimeError("Incomplete key response.")
                verdict = 1
            except self.protocol_error as exc:
                # Only the pinned authority's explicit refusal counts as a denial.
                if str(exc) != "Auth returned alert 1: invalid session key request":
                    raise
                verdict = 0
        self.requests.append((job, ordinal, op, verdict))
        return verdict


@contextmanager
def open_fixture(experiments):
    pointer = experiments / "build/sst-deployment"
    if not pointer.is_file():
        raise RuntimeError("Prepare the SST fixture with 'make sst-prepare' in the experiments repository.")
    stage = Path(pointer.read_text().strip()).resolve()
    python_root = stage / "entity/python"
    if not python_root.is_dir():
        raise RuntimeError("The recorded SST deployment is missing. Run 'make sst-prepare' again.")
    # Never attach the manager to an authority already using these ports.
    for port, kind in [(21900, socket.SOCK_STREAM), (21901, socket.SOCK_STREAM),
                       (21902, socket.SOCK_DGRAM), (21903, socket.SOCK_STREAM)]:
        with socket.socket(socket.AF_INET, kind) as probe:
            if kind == socket.SOCK_STREAM:
                probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(("127.0.0.1", port))
            except OSError as exc:
                raise RuntimeError(f"Loopback port {port} is busy. The example needs its own Auth101.") from exc
    with ExitStack() as stack:
        sys.path.insert(0, str(python_root))
        stack.callback(sys.path.remove, str(python_root))
        from iotauth import IoTAuthContext
        from iotauth.exceptions import AuthProtocolError
        temp = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="shipping-auth-")))
        shutil.copytree(stage / "auth", temp / "auth")
        log = temp / "private.log"
        out = stack.enter_context(log.open("w"))
        auth = subprocess.Popen(["java", "-Djava.net.preferIPv4Stack=true", "-jar",
                                 "target/auth-server-jar-with-dependencies.jar", "-p",
                                 "../properties/exampleAuth101.properties", "-s", (stage/"password").read_text().strip()],
                                 cwd=temp / "auth/auth-server", stdin=subprocess.PIPE, stdout=out,
                                 stderr=subprocess.STDOUT, text=True)
        stack.callback(stop_process, auth)
        end = time.monotonic() + 25
        while "Enter command" not in log.read_text(errors="replace"):
            if auth.poll() is not None or time.monotonic() >= end:
                raise RuntimeError("Private Auth101 failed to start. Check Java 17 and the generated fixture.")
            time.sleep(.05)
        if auth.poll() is not None:
            raise RuntimeError("Private Auth101 exited.")
        entity = stage / "entity/node/example_entities"
        manager = subprocess.Popen(["node", "user.js", "configs/net1/node0.config", "--privilege-json"],
                                   cwd=entity, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True)
        stack.callback(stop_process, manager)
        events = Queue()
        def read_manager():
            for line in manager.stdout:
                if line.startswith("IOTAUTH_"):
                    events.put(line.strip())
        Thread(target=read_manager, daemon=True).start()
        management_event(events, "IOTAUTH_READY")
        # The pinned Python configs resolve certificate paths against this directory.
        original = Path.cwd()
        os.chdir(entity)
        stack.callback(os.chdir, original)
        ctx = IoTAuthContext.from_config("configs/net1/node1.config")
        fixture = Fixture(manager, events, ctx, AuthProtocolError)
        fixture.error = None
        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                self.connection.settimeout(4)
                job, ordinal, decision = -1, -1, -1
                try:
                    job_text, ordinal_text, op = self.rfile.readline(80).decode("ascii").split()
                    job, ordinal = int(job_text), int(ordinal_text)
                    decision = fixture.exchange(job, ordinal, op)
                except Exception as exc:
                    fixture.error = type(exc).__name__  # No key or credential in the trace.
                self.wfile.write(f"{job} {ordinal} {decision}\n".encode("ascii"))
        server = stack.enter_context(socketserver.TCPServer(("127.0.0.1", 0), Handler))
        thread = Thread(target=server.serve_forever, kwargs={"poll_interval": .05}, daemon=True)
        thread.start()
        stack.callback(thread.join, 2)
        stack.callback(server.shutdown)
        fixture.port = server.server_address[1]
        jar = stage / "auth/auth-server/target/auth-server-jar-with-dependencies.jar"
        fixture.jar_sha256 = hashlib.sha256(jar.read_bytes()).hexdigest()
        yield fixture
