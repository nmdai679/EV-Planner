from dataclasses import dataclass, field
from typing import List, Tuple, Optional

@dataclass
class ChargingStation:
    id: str
    name: str
    lat: float
    lon: float
    type: str
    power_kw: float

@dataclass
class TramThuPhi:
    id: str
    name: str
    lat: float
    lon: float
    charge: float

@dataclass
class DuongCaoToc:
    id: str
    name: str
    coordinates: List[Tuple[float, float]]

@dataclass
class EVConfig:
    battery_capacity_kwh: float
    current_battery_percent: float
    full_range_km: float
    consumption_kwh_per_100km: float
    safe_battery_threshold: float

@dataclass(order=True)
class AStarNode:
    f_cost: float
    g_cost: float = field(compare=False)
    h_cost: float = field(compare=False)
    position: Tuple[float, float] = field(compare=False)
    battery_percent: float = field(compare=False)
    charging_stops: Tuple[Tuple[str, float, float], ...] = field(compare=False)
    waypoints: Tuple[Tuple[float, float], ...] = field(compare=False)
   
    def __hash__(self):
        return hash((round(self.position[0],4), round(self.position[1],4), round(self.battery_percent,1)))