import requests
from heapq import heappush, heappop
import folium
from folium.plugins import MarkerCluster
import polyline
from scipy.spatial import cKDTree
import numpy as np

from models import ChargingStation, TramThuPhi, EVConfig, AStarNode
from utils import haversine, simplify_coords
from data_loader import load_data

class EVRoutePlanner:
    def __init__(self):
        self.stations, self.tolls, self.highways = load_data()
        self.cache_geo = {}
        self.cache_routes = {}
        if self.tolls:
            self.toll_coords = np.array([(t.lat, t.lon) for t in self.tolls])
            self.toll_tree = cKDTree(self.toll_coords)
        else:
            self.toll_tree = None
   
    def dist(self, p1, p2):
        return haversine(p1, p2)
    def geocode(self, query):
        if query in self.cache_geo:
            return self.cache_geo[query]
        try:
            r = requests.get(
                f"https://nominatim.openstreetmap.org/search?q={query}&countrycodes=vn&format=json&limit=1",
                headers={'User-Agent':'EVApp'}, timeout=5
            ).json()
            if r:
                res = (float(r[0]['lat']), float(r[0]['lon']))
                self.cache_geo[query] = res
                return res
        except:
            pass
        return None
    def route_passes_through_tolls(self, coords):
        """Kiểm tra route có đi qua trạm thu phí không"""
        if not coords or len(coords) < 2:
            return []
       
        sampled = coords[::max(1, len(coords)//200)]
       
        tolls_hit = []
        for toll in self.tolls:
            toll_pos = (toll.lat, toll.lon)
            if any(self.dist(toll_pos, point) < 0.1 for point in sampled):
                tolls_hit.append(toll)
       
        return tolls_hit
   
    def get_route_osrm(self, start, end, avoid_highways=False, avoid_tolls=False, retries=3):
        """Lấy route từ OSRM với POST-CHECK tránh toll"""
        key = (round(start[0],4), round(start[1],4), round(end[0],4), round(end[1],4), avoid_highways, avoid_tolls)
        if key in self.cache_routes:
            return self.cache_routes[key]
        url = f"http://router.project-osrm.org/route/v1/driving/{start[1]},{start[0]};{end[1]},{end[0]}"
        params = "?overview=full&geometries=polyline&steps=false"
       
        if avoid_highways:
            params += "&exclude=motorway"
       
        full_url = url + params
        print(f" 🌐 OSRM URL: {full_url}")
       
        best_route = None
       
        for attempt in range(retries):
            try:
                r = requests.get(full_url, timeout=15)
                print(f" Attempt {attempt+1}: Status {r.status_code}")
               
                if r.status_code == 200:
                    data = r.json()
                   
                    if data.get('code') == 'Ok' and data.get('routes'):
                        route = data['routes'][0]
                        geometry = route.get('geometry', '')
                       
                        if not geometry:
                            print(f" ⚠️ Empty geometry!")
                            continue
                       
                        coords = polyline.decode(geometry)
                        print(f" ✅ Decoded {len(coords)} coordinates")
                       
                        if len(coords) < 2:
                            print(f" ⚠️ Too few coordinates!")
                            continue
                       
                        result = {
                            'distance': route['distance'] / 1000,
                            'duration': route['duration'] / 3600,
                            'coords': coords
                        }
                       
                        if avoid_tolls:
                            tolls_on_route = self.route_passes_through_tolls(coords)
                            if tolls_on_route:
                                print(f" ⛔ Route đi qua {len(tolls_on_route)} trạm thu phí!")
                                result['distance'] *= 2.5
                                result['duration'] *= 2.0
                                result['has_tolls'] = True
                                result['toll_count'] = len(tolls_on_route)
                            else:
                                print(f" ✅ Route không đi qua trạm thu phí")
                                result['has_tolls'] = False
                                result['toll_count'] = 0
                        else:
                            result['has_tolls'] = False
                            result['toll_count'] = 0
                       
                        if best_route is None or result['distance'] < best_route['distance']:
                            best_route = result
                       
                        if avoid_tolls and not result.get('has_tolls'):
                            break
                           
            except Exception as e:
                print(f" ❌ Exception: {e}")
                continue
       
        if best_route:
            self.cache_routes[key] = best_route
            return best_route
       
        print(f" ⚠️ Using fallback straight line")
        d = self.dist(start, end) * 1.4
        return {
            'distance': d,
            'duration': d / 50,
            'coords': [start, end],
            'has_tolls': False,
            'toll_count': 0
        }
    def is_near_toll(self, pos, radius_km=1.0):
        """Kiểm tra nhanh bằng KD-Tree"""
        if not self.toll_tree: return False
        radius_deg = radius_km / 111.0
        indexes = self.toll_tree.query_ball_point(pos, radius_deg)
        return len(indexes) > 0
    def is_on_highway(self, station_pos):
        """Kiểm tra trạm sạc có nằm trên cao tốc không"""
        for hw in self.highways:
            if any(self.dist(station_pos, hw_point) < 1.0 for hw_point in hw.coordinates):
                return True
        return False
    def find_reachable_stations(self, pos, end, curr_battery_pct, cfg, opts):
        """Tìm trạm sạc khả thi dùng OSRM THỰC TẾ"""
        candidates = []
        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
       
        potential_stations = []
        for station in self.stations:
            air_dist = self.dist(pos, (station.lat, station.lon))
           
            max_range_now = (curr_battery_pct / 100.0) * cfg.full_range_km
            if air_dist > max_range_now * 1.5:
                continue
               
            if opts['avoid_tolls'] and self.is_near_toll((station.lat, station.lon)):
                continue
           
            potential_stations.append((station, air_dist))
        potential_stations.sort(key=lambda x: x[1])
        top_candidates = potential_stations[:10]
        for station, air_dist in top_candidates:
            station_pos = (station.lat, station.lon)
           
            try:
                route_to_station = self.get_route_osrm(pos, station_pos, opts['avoid_highways'], opts['avoid_tolls'])
                dist_km = route_to_station['distance']
               
                battery_needed = (dist_km * kwh_per_km / cfg.battery_capacity_kwh) * 100
                if curr_battery_pct - battery_needed < cfg.safe_battery_threshold:
                    continue
                h_cost = self.dist(station_pos, end)
                candidates.append({
                    'station': station,
                    'distance': dist_km,
                    'heuristic': h_cost,
                    'battery_cost': battery_needed
                })
            except:
                continue
       
        return sorted(candidates, key=lambda x: x['distance'])
    def solve_astar(self, start, end, cfg: EVConfig, opts):
        """A* với OSRM routing thực tế"""
        open_set = []
        heappush(open_set, AStarNode(
            f_cost=0,
            g_cost=0,
            h_cost=0,
            position=start,
            battery_percent=cfg.current_battery_percent,
            charging_stops=(),
            waypoints=(start,)
        ))
       
        visited = set()
        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
       
        while open_set:
            current = heappop(open_set)
           
            state = (round(current.position[0],4), round(current.position[1],4), round(current.battery_percent,1))
            if state in visited:
                continue
            visited.add(state)
           
            route_to_goal = self.get_route_osrm(current.position, end, opts['avoid_highways'], opts['avoid_tolls'])
            dist_to_goal = route_to_goal['distance']
            battery_needed = (dist_to_goal * kwh_per_km / cfg.battery_capacity_kwh) * 100
           
            if current.battery_percent - battery_needed >= cfg.safe_battery_threshold:
                return self.build_final_path(current, end, cfg, opts)
           
            reachable = self.find_reachable_stations(
                current.position, end, current.battery_percent, cfg, opts
            )
           
            for item in reachable:
                station = item['station']
                if any(station.id == stop[0] for stop in current.charging_stops):
                    continue  # Tránh quay lại sạc ở trạm cũ
                dist = item['distance']
                battery_cost = item['battery_cost']
               
                battery_after = current.battery_percent - battery_cost
                for add_percent in [20, 40, 60]:
                    target_battery = min(100, battery_after + add_percent)
                    if target_battery <= battery_after:
                        continue  # Không sạc gì
                    charge_time = ((target_battery - battery_after) / 100 * cfg.battery_capacity_kwh) / station.power_kw
               
                    if opts['priority'] == 'time':
                        step_cost = (dist / 60) + charge_time
                        h = item['heuristic'] / 60
                    elif opts['priority'] == 'distance':
                        step_cost = dist
                        h = item['heuristic']
                    else:
                        step_cost = 1 + charge_time
                        h = 0
               
                    heappush(open_set, AStarNode(
                        f_cost=current.g_cost + step_cost + h,
                        g_cost=current.g_cost + step_cost,
                        h_cost=h,
                        position=(station.lat, station.lon),
                        battery_percent=target_battery,
                        charging_stops=current.charging_stops + ((station.id, battery_after, target_battery),),
                        waypoints=current.waypoints + ((station.lat, station.lon),)
                    ))
       
        return None
    def build_final_path(self, node, end_pos, cfg, opts):
        """Xây dựng đường đi cuối cùng với OSRM polyline"""
        waypoints = list(node.waypoints) + [end_pos]
        all_coords = []
        total_dist = 0
        total_time = 0
       
        print(f"\n🔍 DEBUG: Building path with {len(waypoints)} waypoints")
       
        for i in range(len(waypoints) - 1):
            start_wp = waypoints[i]
            end_wp = waypoints[i+1]
            print(f" Segment {i+1}: {start_wp} → {end_wp}")
           
            route = self.get_route_osrm(start_wp, end_wp, opts['avoid_highways'], opts['avoid_tolls'])
            if route and route.get('coords'):
                segment_coords = route['coords']
                print(f" ✅ OSRM returned {len(segment_coords)} points")
               
                if all_coords and segment_coords:
                    if self.dist(all_coords[-1], segment_coords[0]) < 0.001:
                        segment_coords = segment_coords[1:]
               
                all_coords.extend(segment_coords)
                total_dist += route['distance']
                total_time += route['duration']
            else:
                print(f" ❌ OSRM failed, using fallback")
                if not all_coords or self.dist(all_coords[-1], end_wp) > 0.001:
                    all_coords.append(end_wp)
       
        print(f" 📊 Total coords before simplify: {len(all_coords)}")
       
        if len(all_coords) > 2:
            all_coords = simplify_coords(all_coords, epsilon=0.0003)
            print(f" 📊 Total coords after simplify: {len(all_coords)}")
       
        if len(all_coords) < 2:
            print(f" ⚠️ WARNING: Too few coords, using waypoints directly")
            all_coords = waypoints
       
        stops_info = []
        total_charge_time = 0
        for station_id, battery_in, battery_out in node.charging_stops:
            station = next(s for s in self.stations if s.id == station_id)
            charge_time = ((battery_out - battery_in) / 100 * cfg.battery_capacity_kwh) / station.power_kw
            total_charge_time += charge_time
            stops_info.append({
                'station': station,
                'in': battery_in,
                'out': battery_out
            })
       
        path_tolls = []
        toll_cost = 0
        sampled = all_coords[::max(1, len(all_coords)//100)]
        for toll in self.tolls:
            if min(self.dist((toll.lat, toll.lon), p) for p in sampled) < 0.05:
                path_tolls.append({
                    'name': toll.name,
                    'charge': toll.charge,
                    'lat': toll.lat,
                    'lon': toll.lon
                })
                toll_cost += toll.charge

        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
        route_to_goal = self.get_route_osrm(node.position, end_pos, opts['avoid_highways'], opts['avoid_tolls'])
        dist_to_goal = route_to_goal['distance']
        battery_needed = (dist_to_goal * kwh_per_km / cfg.battery_capacity_kwh) * 100
        final_battery = node.battery_percent - battery_needed
       
        return {
            'coords': all_coords,
            'dist': total_dist,
            'time_drive': total_time,
            'time_charge': total_charge_time,
            'total_time': total_time + total_charge_time,
            'stops': stops_info,
            'tolls': path_tolls,
            'toll_cost': toll_cost,
            'final_bat': final_battery
        }