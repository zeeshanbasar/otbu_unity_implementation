import socket
import json
import numpy as np
from pathlib import Path
from uuid import uuid4

class UnityTerrainController:
    def __init__(self, host='127.0.0.1', port=5555, timeout=30.0):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.data_path = Path(__file__).resolve().parent / "Assets" / "terrain_data.json"
    
    def send_command(self, command_dict):
        """Send a command to Unity and get response"""
        try:
            with socket.create_connection((self.host, self.port), self.timeout) as client:
                client.settimeout(self.timeout)
                message = json.dumps(command_dict).encode("utf-8")
                client.sendall(message)
                client.shutdown(socket.SHUT_WR)

                chunks = []
                while True:
                    chunk = client.recv(4096)
                    if not chunk:
                        break
                    chunks.append(chunk)

            response = json.loads(b"".join(chunks).decode("utf-8"))
            if response.get("status") != "success":
                raise RuntimeError(response.get("message", "Unity command failed"))
            return response
        except (OSError, ValueError, RuntimeError) as exc:
            raise RuntimeError(f"Unity command failed: {exc}") from exc
    
    def move_camera(self, x, y, z):
        """Move the camera to position (x, y, z)"""
        request_id = uuid4().hex
        command = {
            "command": "move_camera",
            "request_id": request_id,
            "x": x,
            "y": y,
            "z": z
        }
        response = self.send_command(command)
        if response.get("request_id") != request_id:
            raise RuntimeError("Unity response request_id does not match the request")
        return response

    def move_and_export(self, x, y, z):
        """Move and export, returning only after Unity completed both operations."""
        request_id = uuid4().hex
        command = {
            "command": "move_and_export",
            "request_id": request_id,
            "x": x,
            "y": y,
            "z": z
        }
        response = self.send_command(command)
        if response.get("request_id") != request_id:
            raise RuntimeError("Unity response request_id does not match the request")
        return response

    def get_highest_point(self):
        """Return Unity's global terrain maximum in Python [east, north, up]."""
        request_id = uuid4().hex
        response = self.send_command({
            "command": "get_highest_point",
            "request_id": request_id,
        })
        if response.get("request_id") != request_id:
            raise RuntimeError("Unity response request_id does not match the request")

        # Unity is [east, up, north]; Python guidance is [east, north, up].
        return np.array([
            response["x"],
            response["z"],
            response["y"],
        ], dtype=float)
    
    def load_terrain_data(self, data_file=None):
        """Load the exported terrain data in new schema format"""
        path = Path(data_file) if data_file else self.data_path
        try:
            with path.open('r', encoding='utf-8') as f:
                data = json.load(f)
            
            x = np.array(data['x'])  # 1D array of x coordinates
            y = np.array(data['y'])  # 1D array of y coordinates
            z = np.array(data['z'])  # 2D array of heights
            
            # print(f"Loaded terrain data:")
            # print(f"  x shape: {x.shape}")
            # print(f"  y shape: {y.shape}")
            # print(f"  z shape: {z.shape}")
            
            if z.shape != (len(y), len(x)) or not np.all(np.isfinite(z)):
                raise ValueError(f"Invalid terrain grid in {path}")
            return {'x': x, 'y': y, 'z': z}
        except FileNotFoundError as exc:
            raise RuntimeError(f"Terrain data file not found at {path}") from exc
        finally:
            # Request-specific exports are single-use snapshots.
            if data_file:
                path.unlink(missing_ok=True)
