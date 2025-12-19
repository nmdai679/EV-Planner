from flask import Flask, render_template_string, request, jsonify
import folium
from folium.plugins import MarkerCluster

from planner import EVRoutePlanner
from models import EVConfig


app = Flask(__name__)
planner = EVRoutePlanner()
HTML = """
<!DOCTYPE html>
<html>
<head>
    <title>EV Smart Planner</title>
    <meta charset="utf-8">
    <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
    <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/font-awesome/6.0.0/css/all.min.css" />
    <style>
        body { margin:0; display:flex; font-family:'Segoe UI', sans-serif; background:#f0f2f5; height:100vh;}
        .sidebar { width:360px; background:white; padding:20px; box-shadow:2px 0 5px rgba(0,0,0,0.1); display:flex; flex-direction:column; overflow-y:auto; z-index:1000;}
        .map { flex:1; }
        h2 { color:#1a73e8; margin-top:0; display:flex; align-items:center; gap:10px; }
        .group { margin-bottom:15px; }
        label { display:block; font-weight:600; margin-bottom:5px; font-size:13px; color:#444; }
        input[type="text"], input[type="number"], select { width:100%; padding:10px; border:1px solid #ddd; border-radius:6px; box-sizing:border-box; }
        .row { display:flex; gap:10px; }
        .options { background:#f8f9fa; padding:10px; border-radius:6px; border:1px solid #eee; }
        .checkbox-group { display:flex; align-items:center; gap:8px; margin-bottom:5px; font-size:13px; cursor:pointer;}
        button { width:100%; padding:12px; background:#1a73e8; color:white; border:none; border-radius:6px; font-weight:bold; cursor:pointer; margin-top:10px; transition:0.2s; }
        button:hover { background:#1557b0; }
        .results { margin-top:20px; border-top:1px solid #eee; padding-top:15px; display:none; }
        .stat-item { display:flex; justify-content:space-between; margin-bottom:8px; font-size:14px; }
        .legend { margin-top:auto; font-size:12px; color:#666; background:#fff; padding:10px; border-radius:8px; border:1px solid #eee;}
        .legend i { width:20px; text-align:center; }
    </style>
</head>
<body>
    <div class="sidebar">
        <h2><i class="fa fa-route"></i> EV Planner</h2>
       
        <div class="group">
            <label>Điểm khởi hành</label>
            <input type="text" id="start" value="Bến Thành, Hồ Chí Minh">
        </div>
        <div class="group">
            <label>Điểm đến</label>
            <input type="text" id="end" value="Đà Lạt, Lâm Đồng">
        </div>
        <div class="group">
            <label>Dung lượng Pin (kWh)</label>
            <input type="number" id="capacity" value="87.7">
        </div>
        <div class="group">
            <label>Pin hiện tại (%)</label>
            <input type="number" id="current" value="90">
        </div>
        <div class="group">
            <label>Pin an toàn (%)</label>
            <input type="number" id="safe_battery" value="10">
        </div>
        <div class="group">
            <label>Số km đi được khi đầy pin (Full Range)</label>
            <input type="number" id="full_range" value="450" placeholder="VD: 400">
            <small style="color:#666; font-size:11px;">*Hệ thống sẽ tự tính mức tiêu thụ điện</small>
        </div>
        <div class="group options">
            <label>Tùy chọn lộ trình:</label>
            <label class="checkbox-group">
                <input type="checkbox" id="avoid_tolls"> ⛔ Tránh trạm thu phí
            </label>
            <label class="checkbox-group">
                <input type="checkbox" id="avoid_highways"> 🛣️ Tránh cao tốc
            </label>
            <div style="margin-top:10px;">
                <label>Ưu tiên:</label>
                <select id="priority">
                    <option value="time">⏱️ Thời gian ngắn nhất</option>
                    <option value="distance">📏 Quãng đường ngắn nhất</option>
                    <option value="charging_stops">🔌 Ít lần sạc nhất</option>
                </select>
            </div>
        </div>
        <button onclick="planRoute()">🚀 TÌM LỘ TRÌNH</button>
        <div id="timer" style="margin-top:5px;color:#555;font-size:13px;"></div>
        <div id="results" class="results"></div>
        <div class="legend">
            <div><i class="fa fa-square" style="color:#2ecc71"></i> Đường đi OSRM</div>
            <div><i class="fa fa-square" style="color:purple"></i> Cao tốc</div>
            <div><i class="fa fa-plug" style="color:blue"></i> Trạm sạc</div>
            <div><i class="fa fa-money-bill" style="color:red"></i> Trạm thu phí</div>
        </div>
    </div>
    <div id="map" class="map"></div>
    <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
    <script>
        var map = L.map('map').setView([14.0583, 108.2772], 6);
        L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png').addTo(map);
        async function planRoute() {
            var btn = document.querySelector('button');
            var timerDiv = document.getElementById('timer');
            btn.innerHTML = '<i class="fa fa-spinner fa-spin"></i> Đang tính toán...';
            btn.disabled = true;
            var seconds = 0;
            timerDiv.innerText = `⏱ Đang tính toán: ${seconds}s`;
            var interval = setInterval(() => {
                seconds++;
                timerDiv.innerText = `⏱ Đang tính toán: ${seconds}s`;
            }, 1000);
            var data = {
                start: document.getElementById('start').value,
                end: document.getElementById('end').value,
                capacity: parseFloat(document.getElementById('capacity').value),
                current: parseFloat(document.getElementById('current').value),
                full_range: parseFloat(document.getElementById('full_range').value),
                safe_battery: parseFloat(document.getElementById('safe_battery').value),
                avoid_tolls: document.getElementById('avoid_tolls').checked,
                avoid_highways: document.getElementById('avoid_highways').checked,
                priority: document.getElementById('priority').value
            };
            try {
                var res = await fetch('/api/plan', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify(data)
                });
                var json = await res.json();
                clearInterval(interval);
                timerDiv.innerText = `✅ Tính toán xong sau ${seconds}s`;
                if(json.success) {
                    var mapDiv = document.getElementById('map');
                    var temp = document.createElement('div');
                    temp.innerHTML = json.map_html;
                    var scripts = temp.getElementsByTagName('script');
                   
                    mapDiv.innerHTML = json.map_html;
                    for(var i=0; i<scripts.length; i++) eval(scripts[i].innerText);
                    var r = json.route;
                    var resDiv = document.getElementById('results');
                    resDiv.style.display = 'block';
                   
                    // Tạo danh sách trạm dừng sạc
                    var stopsList = '';
                    if(r.stops.length > 0) {
                        stopsList = '<div style="margin-top:15px; padding:10px; background:#fff3cd; border-radius:6px; border:1px solid #ffc107;">';
                        stopsList += '<h4 style="margin:0 0 10px 0; color:#856404;"><i class="fa fa-charging-station"></i> Trạm dừng sạc:</h4>';
                        r.stops.forEach((stop, idx) => {
                            var chargeDuration = ((stop.out - stop.in) / 100 * parseFloat(document.getElementById('capacity').value) / stop.station.power_kw).toFixed(1);
                            stopsList += `
                                <div style="margin-bottom:10px; padding:8px; background:white; border-radius:4px; border-left:3px solid #ff9800;">
                                    <div style="font-weight:bold; color:#e65100;">${idx + 1}. ${stop.station.name}</div>
                                    <div style="font-size:12px; color:#666; margin-top:3px;">
                                        📍 Tọa độ: ${stop.station.lat.toFixed(4)}, ${stop.station.lon.toFixed(4)}<br>
                                        ⚡ Công suất: ${stop.station.power_kw} kW<br>
                                        🔋 Pin: ${stop.in.toFixed(1)}% → ${stop.out.toFixed(1)}% (+${(stop.out - stop.in).toFixed(1)}%)<br>
                                        ⏱️ Thời gian sạc: ~${chargeDuration} giờ
                                    </div>
                                </div>
                            `;
                        });
                        stopsList += '</div>';
                    }
                   
                    resDiv.innerHTML = `
                        <h3 style="margin-top:0">🏁 Kết quả</h3>
                        <div class="stat-item"><span>Quãng đường:</span> <b>${r.dist.toFixed(1)} km</b></div>
                        <div class="stat-item"><span>Thời gian lái:</span> <b>${r.time_drive.toFixed(1)} giờ</b></div>
                        <div class="stat-item"><span>Thời gian sạc:</span> <b>${r.time_charge.toFixed(1)} giờ</b></div>
                        <div class="stat-item"><span>Tổng thời gian:</span> <b>${r.total_time.toFixed(1)} giờ</b></div>
                        <div class="stat-item"><span>Số lần sạc:</span> <b>${r.stops.length} lần</b></div>
                        <div class="stat-item"><span>Phí cầu đường:</span> <b style="color:red">${r.toll_cost.toLocaleString()} đ</b></div>
                        <div class="stat-item"><span>Pin tại đích:</span> <b>${r.final_bat.toFixed(1)}%</b></div>
                        ${stopsList}
                    `;
                } else {
                    alert(json.error);
                }
            } catch(e) {
                clearInterval(interval);
                timerDiv.innerText = '';
                alert("Lỗi: " + e);
            }
            btn.innerHTML = '🚀 TÌM LỘ TRÌNH';
            btn.disabled = false;
        }
    </script>
</body>
</html>
"""
@app.route('/')
def home():
    return render_template_string(HTML)
@app.route('/api/plan', methods=['POST'])
def plan():
    try:
        d = request.json
        start = planner.geocode(d['start'])
        end = planner.geocode(d['end'])
        if not start or not end:
            return jsonify({'success': False, 'error': 'Không tìm thấy địa điểm'})
        cfg = EVConfig(
            battery_capacity_kwh=d['capacity'],
            current_battery_percent=d['current'],
            full_range_km=d['full_range'],
            consumption_kwh_per_100km=(d['capacity']/d['full_range'])*100,
            safe_battery_threshold=d.get('safe_battery', 10)
        )
       
        opts = {
            'priority': d['priority'],
            'avoid_tolls': d['avoid_tolls'],
            'avoid_highways': d['avoid_highways']
        }
       
        path = planner.solve_astar(start, end, cfg, opts)
        if not path:
            return jsonify({'success': False, 'error': 'Không tìm thấy lộ trình khả thi.'})
        # Tạo bản đồ
        m = folium.Map(location=start, zoom_start=7)
       
        # Vẽ cao tốc (nếu không tránh)
        if not opts['avoid_highways']:
            for hw in planner.highways:
                folium.PolyLine(hw.coordinates, color='purple', weight=2, opacity=0.3, dash_array='5,5').add_to(m)
        # ==== TRẠM SẠC ====
        # Lấy danh sách ID trạm dừng sạc
        stop_ids = {s['station'].id for s in path.get('stops', [])}
        # MarkerCluster CHỈ cho trạm KHÔNG dừng
        station_cluster = MarkerCluster(name="Trạm sạc khác").add_to(m)
       
        for s in planner.stations:
            if s.id not in stop_ids:
                folium.Marker(
                    [s.lat, s.lon],
                    icon=folium.Icon(color='lightblue', icon='plug', prefix='fa'),
                    popup=f"{s.name} ({s.power_kw} kW)"
                ).add_to(station_cluster)
        # Trạm DỪNG SẠC – vẽ RIÊNG BIỆT, nổi bật
        for stop in path.get('stops', []):
            st = stop['station']
            folium.Marker(
                [st.lat, st.lon],
                icon=folium.Icon(color='orange', icon='bolt', prefix='fa'),
                popup=(
                    f"<b>⚡ TRẠM DỪNG SẠC</b><br>"
                    f"{st.name}<br>"
                    f"Công suất: {st.power_kw} kW<br>"
                    f"Pin vào: {stop['in']:.1f}%<br>"
                    f"Pin ra: {stop['out']:.1f}%"
                ),
                tooltip=f"⚡ {st.name}"
            ).add_to(m)
        # VẼ ĐƯỜNG ĐI OSRM
        folium.PolyLine(
            path['coords'],
            color='#2ecc71',
            weight=6,
            opacity=0.9,
            popup='Lộ trình OSRM'
        ).add_to(m)
       
        # Trạm thu phí
        for t in path.get('tolls', []):
            folium.Marker(
                [t['lat'], t['lon']],
                icon=folium.Icon(color='red', icon='money-bill', prefix='fa'),
                popup=f"{t['name']}: {t['charge']:,.0f}đ"
            ).add_to(m)
        # Start & End markers
        folium.Marker(start, icon=folium.Icon(color='green', icon='play', prefix='fa'), popup='Xuất phát').add_to(m)
        folium.Marker(end, icon=folium.Icon(color='black', icon='flag-checkered', prefix='fa'), popup='Đích').add_to(m)
        # Serialize stops
        path['stops'] = [{
            'station': {
                'id': s['station'].id,
                'name': s['station'].name,
                'lat': s['station'].lat,
                'lon': s['station'].lon,
                'power_kw': s['station'].power_kw
            },
            'in': s['in'],
            'out': s['out']
        } for s in path.get('stops', [])]
        return jsonify({'success': True, 'route': path, 'map_html': m._repr_html_()})
    except Exception as e:
        import traceback
        print(traceback.format_exc())
        return jsonify({'success': False, 'error': str(e)})
