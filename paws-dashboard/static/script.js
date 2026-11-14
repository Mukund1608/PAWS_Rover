"use strict";

const socket = io();

const startingPosition = [42.3868, -72.5301];

const map = L.map("rover-map").setView(
    startingPosition,
    17
);

L.tileLayer(
    "https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png",
    {
        maxZoom: 19,
        attribution: "&copy; OpenStreetMap contributors"
    }
).addTo(map);

const roverMarker = L.marker(startingPosition)
    .addTo(map)
    .bindPopup("PAWS Rover");

const routeCoordinates = [startingPosition];

const roverRoute = L.polyline(
    routeCoordinates,
    {
        weight: 4
    }
).addTo(map);


socket.on("connect", () => {
    const statusDot = document.querySelector(
        ".status-dot"
    );

    statusDot.classList.remove("disconnected");
    statusDot.classList.add("connected");

    document.getElementById(
        "connection-text"
    ).textContent = "Connected";
});


socket.on("disconnect", () => {
    const statusDot = document.querySelector(
        ".status-dot"
    );

    statusDot.classList.remove("connected");
    statusDot.classList.add("disconnected");

    document.getElementById(
        "connection-text"
    ).textContent = "Disconnected";
});


// Frames pushed from the PAWS sim (see nav/scripts/simulate_pet_rescue.py's
// dashboard bridge) as base64 JPEG, relayed by the server the same way as
// the telemetry events. Overwrites the camera-feed img's initial webcam
// src once the sim starts sending real frames.
socket.on("onboard_frame", (data) => {
    document.getElementById(
        "camera-feed"
    ).src = "data:image/jpeg;base64," + data.jpg;
});


socket.on("detection_update", (data) => {
    const animalName = document.getElementById(
        "animal-name"
    );

    const confidenceValue = document.getElementById(
        "confidence-value"
    );

    const inferenceValue = document.getElementById(
        "inference-value"
    );

    const visionStatus = document.getElementById(
        "vision-status"
    );

    if (data.detected) {
        const formattedName = capitalize(data.animal);

        animalName.textContent = formattedName;

        confidenceValue.textContent =
            `${data.confidence}%`;

        visionStatus.textContent =
            `${formattedName} detected`;
    } else {
        animalName.textContent = "None";
        confidenceValue.textContent = "0%";
        visionStatus.textContent = "No animal";
    }

    inferenceValue.textContent =
        `${data.inference_ms} ms`;
});


socket.on("gps_update", (data) => {
    const currentPosition = [
        data.latitude,
        data.longitude
    ];

    roverMarker.setLatLng(currentPosition);

    routeCoordinates.push(currentPosition);

    // Prevent the route array from growing forever.
    if (routeCoordinates.length > 250) {
        routeCoordinates.shift();
    }

    roverRoute.setLatLngs(routeCoordinates);

    map.panTo(currentPosition, {
        animate: true,
        duration: 0.5
    });

    document.getElementById(
        "latitude-value"
    ).textContent = data.latitude.toFixed(6);

    document.getElementById(
        "longitude-value"
    ).textContent = data.longitude.toFixed(6);

    document.getElementById(
        "satellite-value"
    ).textContent = data.satellites;

    document.getElementById(
        "hdop-value"
    ).textContent = data.hdop;
});


socket.on("telemetry_update", (data) => {
    document.getElementById(
        "battery-value"
    ).textContent = `${data.battery}%`;

    document.getElementById(
        "speed-value"
    ).textContent = `${data.speed} m/s`;

    document.getElementById(
        "signal-value"
    ).textContent = `${data.signal}%`;

    document.getElementById(
        "temperature-value"
    ).textContent = `${data.temperature} °C`;

    document.getElementById(
        "sensor-temperature"
    ).textContent = `${data.temperature} °C`;

    document.getElementById(
        "thermal-status"
    ).textContent = `${data.temperature} °C`;

    document.getElementById(
        "ultrasonic-value"
    ).textContent = `${data.ultrasonic} m`;

    document.getElementById(
        "ambient-value"
    ).textContent = `${data.ambient_light} lux`;

    document.getElementById(
        "water-value"
    ).textContent = `${data.water_ml} mL`;

    document.getElementById(
        "fusion-confidence"
    ).textContent = `${data.fusion_confidence}%`;

    document.getElementById(
        "distance-value"
    ).textContent = data.distance_to_pet_m == null
        ? "-- m"
        : `${data.distance_to_pet_m} m`;

    updateDistressScore(data.distress_score);
});


socket.on("mission_update", (data) => {
    const missionState = data.state;

    document.getElementById(
        "mission-state"
    ).textContent = missionState;

    document.querySelectorAll(
        ".state-step"
    ).forEach((element) => {
        const isCurrentState =
            element.dataset.state === missionState;

        element.classList.toggle(
            "active",
            isCurrentState
        );
    });
});


socket.on("mission_event", (data) => {
    addMissionEvent(data.message);
});


socket.on("command_confirmation", (data) => {
    document.getElementById(
        "command-status"
    ).textContent =
        `Command received: ${data.command}`;
});


document.querySelectorAll(
    "[data-command]"
).forEach((button) => {
    button.addEventListener("click", () => {
        const command = button.dataset.command;

        socket.emit(
            "manual_command",
            {
                command: command
            }
        );

        document.getElementById(
            "command-status"
        ).textContent =
            `Sending: ${command}`;
    });
});


function updateDistressScore(score) {
    const safeScore = Math.max(
        0,
        Math.min(10, Number(score))
    );

    document.getElementById(
        "distress-score"
    ).textContent = safeScore;

    document.getElementById(
        "distress-progress"
    ).style.width = `${safeScore * 10}%`;

    const label = document.getElementById(
        "distress-label"
    );

    if (safeScore <= 3) {
        label.textContent = "Low distress level";
    } else if (safeScore <= 6) {
        label.textContent = "Moderate distress level";
    } else {
        label.textContent = "High distress level";
    }
}


function addMissionEvent(message) {
    const eventList = document.getElementById(
        "mission-events"
    );

    const item = document.createElement("li");

    const currentTime = new Date().toLocaleTimeString(
        [],
        {
            hour: "2-digit",
            minute: "2-digit"
        }
    );

    item.textContent = `${currentTime} — ${message}`;

    eventList.prepend(item);

    while (eventList.children.length > 8) {
        eventList.removeChild(
            eventList.lastElementChild
        );
    }
}


function capitalize(value) {
    if (!value) {
        return "";
    }

    return (
        value.charAt(0).toUpperCase()
        + value.slice(1)
    );
}