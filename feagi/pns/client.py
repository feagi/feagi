"""
FEAGI agent client.

``brain_input`` and ``brain_output`` are the way to send sensors and move a body.
This client is kept for programs that only connect and disconnect through it: it
uses the same connection they do.
"""

import base64
import binascii
import logging
from enum import Enum
from typing import Any, List, Optional, Tuple

from feagi.pns import session as _session

logger = logging.getLogger("feagi.pns.client")

class AgentType(Enum):
    """Agent type enum"""
    SENSORY = "sensory"
    MOTOR = "motor"
    BOTH = "both"


def _name_of_id(agent_id: str) -> str:
    """The name in ``agent_id`` when it is an agent descriptor, else ``agent_id`` itself."""
    try:
        is_descriptor = len(base64.b64decode(agent_id, validate=True)) == 48
    except (ValueError, binascii.Error):
        is_descriptor = False
    return _session.agent_name_of(agent_id) if is_descriptor else agent_id


class FeagiAgentClient:
    """
    Connects and disconnects. What it connects with is what the program
    registered on ``brain_input`` and ``brain_output``.
    """

    @staticmethod
    def is_feagi_reachable(
        host: str,
        port: int,
        timeout: float,
    ) -> bool:
        """
        Quick lightweight check if FEAGI is reachable
        
        This method performs a TCP socket connection test WITHOUT initializing
        the SDK or creating any background threads. Use this before creating
        a client to determine if FEAGI is available.
        
        Args:
            host: FEAGI hostname or IP address.
            port: FEAGI registration port.
            timeout: Connection timeout in seconds.
        
        Returns:
            True if FEAGI registration port is reachable, False otherwise
        
        Example:
            ```python
            if FeagiAgentClient.is_feagi_reachable("192.168.1.100"):
                client = FeagiAgentClient("my_agent", AgentType.SENSORY)
                client.configure(feagi_host="192.168.1.100")
                client.connect()
            else:
                print("Running in standalone mode")
                run_without_feagi()
            ```
        
        Note:
            This is a pure Python implementation using socket module,
            NO Rust SDK or ZMQ dependencies are initialized.
        """
        import socket
        
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(timeout)
            result = sock.connect_ex((host, port))
            sock.close()
            return result == 0
        except Exception as e:
            logger.debug(f"FEAGI reachability check failed: {e}")
            return False

    #: Set by the first Ctrl+C of :meth:`setup_graceful_shutdown`
    _stopping = False

    def __init__(self, agent_id: str, agent_type: AgentType, session: Any = None):
        self.agent_id = agent_id
        self.agent_type = agent_type
        self._session = session or _session.session
        self._connected = False
        self._configured = False
        self._feagi_host: Optional[str] = None
        self._timeout_s = 15.0

    def configure(
        self,
        feagi_host: str,
        registration_port: Optional[int] = None,
        sensory_port: Optional[int] = None,
        motor_port: Optional[int] = None,
        agent_descriptor_b64: Optional[str] = None,
        auth_token_b64: Optional[str] = None,
        *,
        feagi_port: Optional[int] = None,
        connection_timeout_ms: int = 15000,
        agent_uuid: Optional[str] = None,
        **old_arguments: Any,
    ) -> None:
        """
        Where FEAGI is. Arguments of earlier versions are still taken and named
        in a warning.
        """
        if not feagi_host:
            raise ValueError("feagi_host must be provided explicitly.")
        if connection_timeout_ms <= 0:
            raise ValueError("connection_timeout_ms must be > 0.")
        _session.warn_no_effect(
            logger,
            registration_port=registration_port,
            sensory_port=sensory_port,
            motor_port=motor_port,
            auth_token_b64=auth_token_b64,
            **old_arguments,
        )
        name = _session.agent_name_of(agent_descriptor_b64) or _name_of_id(self.agent_id)
        self._session.configure(
            host=feagi_host, port=feagi_port, name=name, agent_uuid=agent_uuid
        )
        self._feagi_host = feagi_host
        self._timeout_s = connection_timeout_ms / 1000.0
        self._configured = True

    def connect(self, graceful: bool = False) -> bool:
        """
        Register with FEAGI. With ``graceful`` a failure gives False instead of
        ``RuntimeError``.
        """
        if not self._configured:
            raise RuntimeError("Call configure() before connect().")
        try:
            self._session.join("client", self._timeout_s)
        except RuntimeError as exc:
            if not graceful:
                raise
            logger.warning("Could not connect to FEAGI: %s", exc)
            return False
        self._connected = True
        self._stopping = False
        return True

    def is_connected(self) -> bool:
        return self._connected and not self._stopping and self._session.is_connected

    def send_sensory_data(self, neuron_pairs: List[Tuple[int, float]], blocking: bool = False) -> bool:
        raise _session.not_supported("stimulating areas by ID")

    def send_sensory_bytes(self, payload: bytes):
        raise _session.not_supported("stimulating areas by ID")

    def set_motor_cortical_ids(self, cortical_ids: List[str]) -> None:
        _session.warn_no_effect(logger, cortical_ids=cortical_ids)

    def receive_motor_data_raw(self, blocking: bool = False) -> Optional[bytes]:
        raise _session.not_supported("raw motor data")

    def send_device_configuration(self, device_registrations_json: str, *args: Any, **kwargs: Any) -> None:
        """Registration carries the sensors and motors, so there is nothing to send."""
        _session.warn_no_effect(logger, device_registrations_json=device_registrations_json)

    def negotiate_io_assignments(self, connector: Any, **kwargs: Any) -> None:
        """FEAGI assigns no unit numbers yet."""
        return None

    def reconnect(self, reason: Optional[str] = None) -> None:
        """Register anew."""
        if not self._configured:
            raise RuntimeError("Cannot reconnect: call configure() and connect() first.")
        logger.info("Registering with FEAGI again (reason=%s)", reason)
        self._session.disconnect()
        self.connect()

    def disconnect(self, timeout: float = 0.1):
        if self._connected:
            self._connected = False
            self._session.leave("client")
            logger.info("Disconnected %s", self.agent_id)

    def detect_cortical_area_resolution(
        self,
        cortical_area: str,
        feagi_host: Optional[str] = None,
    ) -> Optional[Tuple[int, int, int]]:
        """
        Detect the resolution (dimensions) of a cortical area from FEAGI
        
        Args:
            cortical_area: Name of the cortical area (e.g., "iic400")
            feagi_host: Optional FEAGI host. If not provided, uses configured
                host.
        
        Returns:
            Tuple of (width, height, depth) if successful, None otherwise
            
        Note:
            Requires FEAGI to be running and accessible via REST API (port
            8000)
        """
        try:
            import requests
            
            # Use provided host or fall back to configured host
            host = feagi_host or self._feagi_host
            if not host:
                logger.warning(
                    "No FEAGI host specified for resolution detection",
                )
                return None
            
            # Query FEAGI REST API for cortical area properties
            api_url = (
                f"http://{host}:8000/v1/cortical_area/multi/"
                "cortical_area_properties"
            )
            payload = [cortical_area]  # API expects array, not object
            
            logger.debug(
                "Querying FEAGI for '%s' dimensions...",
                cortical_area,
            )
            response = requests.post(
                api_url,
                json=payload,
                timeout=2.0,
            )
            
            if response.status_code == 200:
                properties_dict = response.json()
                
                # Response format: dict with cortical_id as key
                # Get the cortical area properties
                area = properties_dict.get(cortical_area)
                if area:
                    dimensions = area.get("dimensions", [])
                    
                    if len(dimensions) == 3:
                        x_dim, y_dim, z_dim = dimensions
                        logger.info(
                            "Detected %s resolution: %sx%sx%s",
                            cortical_area,
                            x_dim,
                            y_dim,
                            z_dim,
                        )
                        return (x_dim, y_dim, z_dim)
                    else:
                        logger.warning(
                            "Cortical area '%s' has invalid dimensions: %s",
                            cortical_area,
                            dimensions,
                        )
                        return None
                
                # Not found in response
                logger.warning(
                    "Cortical area '%s' not found in FEAGI",
                    cortical_area,
                )
                return None
            else:
                if response.status_code == 404:
                    logger.warning(
                        "FEAGI cortical area endpoint not found (HTTP 404) - "
                        "likely no genome loaded yet",
                    )
                else:
                    logger.warning(
                        "Failed to query FEAGI cortical properties: HTTP %s",
                        response.status_code,
                    )
                return None
                
        except ImportError:
            logger.warning(
                "'requests' library not available - install with: pip install "
                "requests",
            )
            return None
        except Exception as e:
            logger.debug("Resolution detection failed: %s", e)
            return None

    def __enter__(self):
        """Context manager entry"""
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit - auto-disconnect"""
        self.disconnect()

    def __del__(self):
        """Destructor - auto-disconnect"""
        if getattr(self, "_connected", False):
            self.disconnect()

    def setup_graceful_shutdown(
        self,
        running_flag: Optional[List[bool]] = None,
    ):
        """
        Setup graceful shutdown with Ctrl+C handling
        
        This installs a signal handler that:
        - First Ctrl+C: Sets running flag to False (graceful shutdown)
        - Second Ctrl+C: Forces immediate exit
        
        Args:
            running_flag: Optional list with single bool element [True/False]
                         If provided, first Ctrl+C will set running_flag[0] =
                         False. If not provided, only the agent's internal
                         state is affected.
        
        Returns:
            The running_flag list (created if not provided)
        
        Example:
            client = FeagiAgentClient("my-agent", AgentType.SENSORY)
            client.configure(...)
            client.connect()
            
            running = client.setup_graceful_shutdown()
            while running[0]:
                # Your agent loop
                pass
        """
        import signal
        import sys
        
        if running_flag is None:
            running_flag = [True]
        
        interrupt_count = [0]
        
        def signal_handler(sig, frame):
            interrupt_count[0] += 1
            if interrupt_count[0] == 1:
                logger.info(
                    "Received interrupt signal - shutting down gracefully...",
                )
                running_flag[0] = False
                self._stopping = True  # disconnect() still closes the connection
            else:
                logger.warning("Received second interrupt - forcing exit NOW")
                sys.exit(1)
        
        signal.signal(signal.SIGINT, signal_handler)
        signal.signal(signal.SIGTERM, signal_handler)
        
        return running_flag


def create_agent(
    agent_id: str,
    agent_type: AgentType,
    feagi_host: str,
    **kwargs
) -> FeagiAgentClient:
    """
    Quick helper to create and configure an agent
    
    Args:
        agent_id: Unique agent identifier
        agent_type: Agent type (SENSORY, MOTOR, or BOTH)
        feagi_host: FEAGI hostname or IP
        **kwargs: Additional configuration arguments (passed to configure())
    
    Returns:
        Configured (but not connected) FeagiAgentClient
    
    Example:
        ```python
        from feagi.pns import create_agent, AgentType
        
        client = create_agent(
            "my_camera",
            AgentType.SENSORY,
            feagi_host="localhost",
            vision_unit=("camera", 640, 480, 3, "vision", 0)
        )
        client.connect()
        ```
    """
    client = FeagiAgentClient(agent_id, agent_type)
    client.configure(feagi_host=feagi_host, **kwargs)
    return client
