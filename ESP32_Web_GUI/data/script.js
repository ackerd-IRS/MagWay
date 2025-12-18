// Round a number to 2 decimal places
function round2(num) {
    return Math.round(num * 100) / 100;
}

// Initialize linear gauge for position
var gauge = new LinearGauge({
  renderTo: 'position-gauge',
  width: 400,
  height: 120,
  units: 'Position cm',
  barBeginCircle: false,
  minValue: 0,
  maxValue: 200,
  majorTicks: ["0","20","40","60","80","100","120","140","160","180","200"],
  highlights: [{ from: 0, to: 0, color: "#f0f7f7ff" }],
  colorNeedle: "#ff0000",
  colorNeedleEnd: "#ff0000",
  colorPlate: "#fff",
  colorBarProgress: "#049faa",
  minorTicks: 2,
  strokeTicks: true,
  numberSide: "left",
  borderShadowWidth: 0,
  borders: false,
  valueBox: true,
  colorValueBoxRect: "#049faa",
  colorValueBoxRectEnd: "#049faa",
  colorValueBoxBackground: "#f1fbfc",
  valueDec: 2,
  valueInt: 1,
  value: 0,
  animation: false,
  animationDuration: 0
}).draw();

// Initialize radial gauge for velocity
var gaugeHum = new RadialGauge({
  renderTo: 'speed-gauge',
  width: 300,
  height: 300,
  units: "speed cm/s",
  minValue: 0,
  maxValue: 25,
  valueBox: false,
  colorPlate: "#fff",
  borderShadowWidth: 0,
  borders: false,
  needleType: "line",
  colorNeedle: "#ff0000",
  colorNeedleEnd: "#ff0000",
  needleWidth: 2,
  needleCircleSize: 3,
  colorNeedleCircleOuter: "#03C0C1",
  needleCircleOuter: true,
  needleCircleInner: false,
  animation: true,
  animationDuration: 50,
  animationRule: "linear",
  majorTicks: ["0","5","10","15","20","25"],
  minorTicks: 1,
  highlights: [{ from: 20, to: 25, color: "#03C0C1" }]
}).draw();

let currentDirection = null;

// Set up EventSource for server-sent events from ESP32
document.addEventListener("DOMContentLoaded", function() {
    const evtSource = new EventSource("/events");

    // Update Pod connection status
    evtSource.addEventListener("status_pod", function(e) {
        const data = JSON.parse(e.data);
        document.getElementById("pod_status").style.color = (data.status_pod === 1) ? "#44ff00" : "#dc1a0f";
    });

    // Update Track connection status
    evtSource.addEventListener("status_track", function(e) {
        const data = JSON.parse(e.data);
        document.getElementById("track_status").style.color = (data.status_track === 1) ? "#44ff00" : "#dc1a0f";
    });

    // Update Battery SOC
    evtSource.addEventListener("battery_soc", function(e) {
        const data = JSON.parse(e.data);
        document.getElementById("battery-soc").textContent = round2(data.battery_soc);
    });

    // Frequent data from pod: position, velocity, obstacles
    evtSource.addEventListener("frequentFromPod", function(e) {
        const data = JSON.parse(e.data);

        // Update gauges and text
        document.getElementById("position-value-box").textContent = round2(data.position);
        document.getElementById("velocity-value-box").textContent = round2(data.velocity);
        document.getElementById("distance").textContent = round2(data.position);
        gauge.value = round2(data.position);
        gaugeHum.value = round2(data.velocity);

        // Update obstacle indicator based on current direction
        if (currentDirection === 1) {
            document.getElementById("obstacle").style.backgroundColor = (data.obstacle_right < 10) ? "#dc1a0f" : "#44ff00";
        }
        if (currentDirection === 2) {
            document.getElementById("obstacle").style.backgroundColor = (data.obstacle_left < 10) ? "#dc1a0f" : "#44ff00";
        }
    });

    // Infrequent data from pod: obstacles, pod temperature, battery voltage
    evtSource.addEventListener("infrequentFromPod", function(e) {
        const data = JSON.parse(e.data);
        document.getElementById("R_object1").style.backgroundColor = (data.R_object1 < 10) ? "#dc1a0f" : "#44ff00";
        document.getElementById("R_object2").style.backgroundColor = (data.R_object2 < 10) ? "#dc1a0f" : "#44ff00";
        document.getElementById("R_object3").style.backgroundColor = (data.R_object3 < 10) ? "#dc1a0f" : "#44ff00";
        document.getElementById("L_object1").style.backgroundColor = (data.L_object1 < 10) ? "#dc1a0f" : "#44ff00";
        document.getElementById("L_object2").style.backgroundColor = (data.L_object2 < 10) ? "#dc1a0f" : "#44ff00";
        document.getElementById("L_object3").style.backgroundColor = (data.L_object3 < 10) ? "#dc1a0f" : "#44ff00";
        document.getElementById("pod-temp").textContent = round2(data.temp_pod);
        document.getElementById("battery-voltage").textContent = round2(data.battery_voltage);
    });

    // Track data: coil temperature and motion direction
    evtSource.addEventListener("fromTrack", function(e) {
        const data = JSON.parse(e.data);

        // Update coil temperature
        document.getElementById("coil-temp").textContent = round2(data.temp_track);

        // Change stop button color on overheat
        document.getElementById("spool-is").style.backgroundColor = (data.temp_track > 70) ? "#dc1a0f" : "#049faa";

        // Reset all motion buttons shadow
        document.getElementById("links-button").style.boxShadow = "none";
        document.getElementById("stop-button").style.boxShadow = "none";
        document.getElementById("rechts-button").style.boxShadow = "none";
        document.getElementById("spool-is").style.boxShadow = "none";

        // Highlight current direction button
        currentDirection = data.direction_is;
        switch (data.direction_is) {
          case 0: document.getElementById("stop-button").style.boxShadow = "4px 4px 8px rgba(0,0,0,0.9)"; break;
          case 1: document.getElementById("rechts-button").style.boxShadow = "4px 4px 8px rgba(0,0,0,0.9)"; break;
          case 2: document.getElementById("links-button").style.boxShadow = "4px 4px 8px rgba(0,0,0,0.9)"; break;
          case 8: document.getElementById("spool-is").style.boxShadow = "4px 4px 8px rgba(0,0,0,0.9)"; break;
        }
    });
});

// Send motion direction command to ESP32
function sendDirection(direction) {
    const data = { direction: direction };
    fetch("/gui_direction", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(data)
    })
    .then(response => response.text())
    .then(text => console.log("ESP32 response:", text))
    .catch(err => console.error(err));
}

// Send calibration state to ESP32
function calibrate(state) {
    const data = { calibrate: state };
    fetch("/gui_calibrate", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(data)
    })
    .then(response => response.text())
    .then(text => console.log("ESP32 response:", text))
    .catch(err => console.error(err));
}

// Send manual position set to ESP32
function sendPosition() {
    const position = parseInt(document.getElementById('position_set').value, 10);
    fetch("/gui_position", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ position_to_set: position })
    })
    .then(response => response.text())
    .then(text => console.log("ESP32 response:", text))
    .catch(err => console.error(err));
}
