import json
import urllib.request

class RLClient:
    """HTTP client for the local RL policy server."""
    def __init__(self, url_base: str = "http://127.0.0.1:5005", timeout: float = 0.5):
        self.url_act = f"{url_base}/act"
        self.timeout = timeout

    def predict(self, obs):
        """Send observation (1D list/np array) and get action list."""
        if hasattr(obs, "tolist"):
            obs = obs.tolist()
        payload = json.dumps({"obs": obs}).encode("utf-8")
        req = urllib.request.Request(self.url_act, data=payload,
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        return data["action"]
