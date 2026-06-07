local tanks = require("tanks")
local PID = require("pid")
local link = require("link")   -- shared bridge to the touch console
local gui = require("gui")     -- builds the console UI; run in the background below
monitors = { peripheral.find("monitor") }
gimbal = peripheral.wrap("gimbal_sensor_1")
FL1 = peripheral.wrap("ion_thruster_28")
FL2 = peripheral.wrap("ion_thruster_29")
FL = { FL1, FL2 }
FR1 = peripheral.wrap("ion_thruster_30")
FR2 = peripheral.wrap("ion_thruster_31")
FR = {FR1, FR2}
BR1 = peripheral.wrap("ion_thruster_24")
BR2 = peripheral.wrap("ion_thruster_25")
BR = {BR1, BR2}
BL1 = peripheral.wrap("ion_thruster_26")
BL2 = peripheral.wrap("ion_thruster_27")
BL = {BL1, BL2}

steerFL = peripheral.wrap("ion_thruster_34")
steerFR = peripheral.wrap("ion_thruster_33")
steerBR = peripheral.wrap("ion_thruster_32")
steerBL = peripheral.wrap("ion_thruster_35")

go1 = peripheral.wrap("ion_thruster_9")
go2 = peripheral.wrap("ion_thruster_20")
go3 = peripheral.wrap("ion_thruster_18")
go = {go1, go2, go3}

retro1 = peripheral.wrap("ion_thruster_2")
retro2 = peripheral.wrap("ion_thruster_3")
retro3 = peripheral.wrap("ion_thruster_16")
retro4 = peripheral.wrap("ion_thruster_17")

retro = {retro1, retro2, retro3, retro4}

altSensor = peripheral.wrap("altitude_sensor_1")
steerRelay = peripheral.wrap("redstone_relay_7")
controlRelay = peripheral.wrap("redstone_relay_6")
altRelay = peripheral.wrap("redstone_relay_5")
bearingNavTable = peripheral.wrap("navigation_table_2")

longVel = peripheral.wrap("velocity_sensor_5")
altVel = peripheral.wrap("velocity_sensor_3")
lateralVel = peripheral.wrap("velocity_sensor_4")

x,y,z = gps.locate()

local stableCap = 3
local altCap = 3

local hoverThrust = (((sublevel.getMass() * 11) / 8) / 30000) * 15

-- Gains (kp/ki/kd) are not set here -- they are loaded from the saved config
-- by the console and pushed in via link.command.pids before the first loop.
-- Only the controller structure (output clamps, scale, angular flag) lives here.
local rollPID = PID.new({
    scale = 1,
    minOutput = -stableCap,
    maxOutput = stableCap
})
local pitchPID = PID.new({
    scale = 1,
    minOutput = -stableCap,
    maxOutput = stableCap
})
local altPID = PID.new({
    scale = 1,
    minOutput = -altCap,
    maxOutput = altCap
})
local lateralPosPID = PID.new({
    scale = 1,
    minOutput = -15,
    maxOutput = 15
})
local longPosPID = PID.new({
    scale = 1,
    minOutput = -15,
    maxOutput = 15
})
local headingPID = PID.new({
    minOutput = -8,
    maxOutput = 8,
    angularPID = true
})

-- Maps the console's loop names to the live controllers above.
local guiPids = {
    roll = rollPID, pitch = pitchPID, alt = altPID,
    lateral = lateralPosPID, longitudinal = longPosPID, heading = headingPID,
}
local appliedPidEpoch = -1

-- Autopilot transit profile --------------------------------------------------
local SAFE_Y        = 400   -- climb to this altitude before cruising to target
local ARRIVE_RADIUS = 5     -- horizontal blocks from target that counts as arrived
local ALT_TOL       = 3     -- altitude tolerance for "reached safe level"

apPhase  = "idle"           -- idle | climb | cruise | descend (global for logging)
local apTarget = nil        -- destination currently being flown to

local function sameTarget(a, b)
    return a and b and a.x == b.x and a.y == b.y and a.z == b.z
end

-- Point the ship's nose from its current position toward the target. Matches
-- the heading convention used by the position transform: ship-forward points in
-- world direction (cos h, sin h) over (x, z), and headingDeg = deg(h) + 90.
local function aimAtTarget(t)
    local desiredRad = math.atan(t.z - z, t.x - x)
    headingHold = (math.deg(desiredRad) + 90) % 360
end

-- (Re)start the climb -> cruise -> descend sequence toward a target.
local function beginAutopilot(t)
    apTarget = { x = t.x, y = t.y, z = t.z }
    aimAtTarget(apTarget)       -- 1. turn to face the destination
    xHold, zHold = x, z         --    hold current position while we climb
    apPhase = "climb"           -- 2. go up to the safe cruise altitude first
end

-- Pull the latest commands from the touch console (PID gains + autopilot).
local function applyGuiCommands(curAlt)
    local cmd = link.command

    -- Adopt new PID gains only when the console bumps the epoch.
    if cmd.pidEpoch ~= appliedPidEpoch then
        for name, ctrl in pairs(guiPids) do
            local g = cmd.pids[name]
            if g then ctrl.kp, ctrl.ki, ctrl.kd = g.p, g.i, g.d end
        end
        appliedPidEpoch = cmd.pidEpoch
    end

    -- Hold-mode switches from the Control tab.
    posStable = cmd.modes.posHold
    rotStable = cmd.modes.rotHold
    brakeDamp = cmd.modes.brakeDamp

    autopilot = cmd.autopilot and cmd.target ~= nil

    if not autopilot then
        -- On disengage, freeze where we are so the ship just holds position.
        if apPhase ~= "idle" then
            if x ~= nil and z ~= nil then xHold, zHold = x, z end
            altHold     = curAlt
            headingHold = headingDeg
        end
        apPhase, apTarget = "idle", nil
        return
    end

    -- Need a GPS fix before we can take a bearing or freeze a start point.
    if x == nil or z == nil then return end

    -- (Re)start the sequence on engage, or when the target moves mid-flight.
    if apPhase == "idle" or not sameTarget(apTarget, cmd.target) then
        beginAutopilot(cmd.target)
    end

    -- The phases cascade: a single call can advance more than one stage.
    if apPhase == "climb" then
        altHold = SAFE_Y                          -- 2. climb to safe altitude
        if curAlt >= SAFE_Y - ALT_TOL then
            apPhase = "cruise"
        end
    end

    if apPhase == "cruise" then
        altHold = SAFE_Y
        xHold, zHold = apTarget.x, apTarget.z     -- 3. navigate to destination
        local dx, dz = apTarget.x - x, apTarget.z - z
        if dx * dx + dz * dz <= ARRIVE_RADIUS * ARRIVE_RADIUS then
            apPhase = "descend"
        end
    end

    if apPhase == "descend" then
        xHold, zHold = apTarget.x, apTarget.z     -- 4. drop to the waypoint's Y
        altHold = apTarget.y
    end
end

function monitorClear()
    do return end
    for _,v in ipairs(monitors) do
        v.clear()
        v.setCursorPos(1, 1)
    end
    monitorCursorY = 1
end
function clamp(thrust, min, max)
    return math.min(math.max(thrust, min), max)
end
function round(num)
    return math.floor(num + 0.5)
end
function map(frac, min, max)
    return min + (frac * (max-min))
end
function log(s)
    print(s)
    do return end
    for _, monitor in ipairs(monitors) do
        monitor.setCursorPos(1, monitorCursorY)
        monitor.write(s)
    end
    monitorCursorY = monitorCursorY + 1
end
function hasAltInput()
    return upInp > 0 or downInp > 0
end
function hasSteerInput()
    return leftSteer > 0 or rightSteer > 0
end
function hasPosInput()
    return leftLateral > 0 or rightLateral > 0 or
            accelerate > 0 or brake > 0
end
local function multiplyMatrices(matrixA, matrixB)
    local rowsA = #matrixA
    local colsA = #matrixA[1]
    local colsB = #matrixB[1]

    local result = {}
    for i = 1, rowsA do
        result[i] = {}
        for j = 1, colsB do
            local sum = 0
            for k = 1, colsA do
                sum = sum + matrixA[i][k] * matrixB[k][j]
            end
            result[i][j] = sum
        end
    end
    return result
end
local function angleDelta(a, b)
    local d = (a - b) % 360
    if d > 180 then d = d - 360 end
    return d
end
local function getHeadingRad()
    return math.atan(-z, -x) - angleFromOrigin
end
local function getHeadingDeg()
    local hRad = getHeadingRad()
    return (math.deg(hRad) + 90) % 360
end

local dt = 0.050
altHold = altSensor.getHeight()   -- global: also written by applyGuiCommands()
manualAlt = false
manualPos = false
manualRot = false
velocityThreshold = 5
rotVelocityThreshold = 5
x, y, z = gps.locate()
lateralError, longError = 0,0
xHold, zHold = x,z
angleFromOrigin = bearingNavTable.getRelativeAngleRad()
headingRad = getHeadingRad()
headingDeg = getHeadingDeg()
headingHold = headingDeg
autopilot = false

rotStable = true
posStable = true
brakeDamp = true

function mainLoop()
    while true do
        _, err = pcall(flightLoop)
        log("Ran into error")
        log(err)
        sleep(3)
    end
end

function flightLoop()
    while true do

        term.clear()
        term.setCursorPos(1, 1)
        monitorClear()

        log(string.format("Target: (%.2f, %.2f)", xHold, zHold))
        log(string.format("TarErr: (%.2f, %.2f)", lateralError, longError))

        local startTime = os.clock()
        local angles = gimbal.getAngles()
        local roll = angles[1]
        local pitch = angles[2]
        local alt = altSensor.getHeight()
        angleFromOrigin = bearingNavTable.getRelativeAngleRad()
        lastHeading = headingDeg
        headingRad = getHeadingRad()
        headingDeg = getHeadingDeg()

        applyGuiCommands(alt)

        goVal = 0
        retroVal = 0
        steerFLVal = 0
        steerBLVal = 0
        steerFRVal = 0
        steerBRVal = 0

        -- whether each hold loop actually drives thrusters this tick
        altHoldActive = false
        rotHoldActive = false
        posHoldActive = false

        local powered = controlRelay.getInput("front")
        leftLateral = controlRelay.getAnalogInput("left")
        rightLateral = controlRelay.getAnalogInput("right")
        leftSteer = map(steerRelay.getAnalogInput("left")/15, 0, 3)
        rightSteer = map(steerRelay.getAnalogInput("right")/15, 0, 3)
        accelerate = steerRelay.getAnalogInput("back")
        brake = steerRelay.getAnalogInput("top")
        upInp = altRelay.getAnalogInput("left")
        downInp = altRelay.getAnalogInput("right")

        lateralVelocity = lateralVel.getVelocity()
        longVelocity = longVel.getVelocity()
        rotVelocity = angleDelta(headingDeg,lastHeading) / dt

        -- ALTITUDE CONTROL
        if hasAltInput() then
            manualAlt = true
            if upInp > 0 then
                altThrust = 3
            else
                altThrust = -3
            end
        else
            altVelocity = altVel.getVelocity()
            belowAltVelThreshold = math.abs(altVelocity) < velocityThreshold
            if manualAlt and belowAltVelThreshold then
                altHold = alt
                manualAlt = false
            end
            if belowAltVelThreshold then
                altThrust = altPID:update(altHold, alt, dt)
                altHoldActive = true
            elseif brakeDamp then
                altThrust = -2 * (altVelocity/math.abs(altVelocity))
            else
                altThrust = 0
            end
        end

        -- ROTATIONAL CONTROL
        if hasSteerInput() then
            manualRot = true

            steerFLVal = rightSteer
            steerFRVal = leftSteer
            steerBRVal = rightSteer
            steerBLVal = leftSteer
        elseif rotStable or autopilot then
            belowRotVelThreshold = math.abs(rotVelocity) < rotVelocityThreshold

            -- Update heading hold if below speed threshold and not autopilot
            if manualRot and belowRotVelThreshold and not autopilot then
                headingHold = headingDeg
                manualRot = false
            end

            -- Attempt to hold rotation if going slow, or on autopilot
            if belowRotVelThreshold or autopilot then
                headingThrust = headingPID:update(headingHold, headingDeg, dt)
                rotHoldActive = true

                log(string.format("Heading thrust: %.2f", headingThrust))

                steerFLVal = steerFLVal + headingThrust
                steerBLVal = steerBLVal - headingThrust
                steerFRVal = steerFRVal - headingThrust
                steerBRVal = steerBRVal + headingThrust

            elseif brakeDamp then
                -- Otherwise apply braking forces to slow rotation
                rotVelSign = rotVelocity/math.abs(rotVelocity)
                steerFLVal = steerFLVal - (8 * rotVelSign)
                steerBLVal = steerBLVal + (8 * rotVelSign)
                steerFRVal = steerFRVal + (8 * rotVelSign)
                steerBRVal = steerBRVal - (8 * rotVelSign)
            end
        end

        -- POSITIONAL CONTROL
        if hasPosInput() then
            manualPos = true

            steerFLVal = steerFLVal + rightLateral
            steerBLVal = steerBLVal + rightLateral
            steerFRVal = steerFRVal + leftLateral
            steerBRVal = steerBRVal + leftLateral

            goVal = accelerate
            retroVal = brake
        elseif posStable or autopilot then
            belowVelThreshold = math.abs(lateralVelocity) < velocityThreshold and math.abs(longVelocity) < velocityThreshold
            -- Update position hold if below speed threshold and not autopilot
            if manualPos and belowVelThreshold and not autopilot then
                if x ~= nil and z ~= nil then
                    xHold = x
                    zHold = z
                    manualPos = false
                end
            end

            -- Attempt to hold position if going slow, or on autopilot
            if belowVelThreshold or autopilot then
                local posTargVec = {{xHold - x}, {zHold - z}}
                local coordTransformMat = { {math.cos(headingRad), math.sin(headingRad)}, {-math.sin(headingRad), math.cos(headingRad)} }

                local posInShipCoords = multiplyMatrices(coordTransformMat, posTargVec)
                lateralError = posInShipCoords[2][1]
                longError = posInShipCoords[1][1]

                lateralThrust = -lateralPosPID:update(0, lateralError, dt)
                longThrust = -longPosPID:update(0, longError, dt)
                posHoldActive = true

                log(string.format("lat,long thrusts: %.2f, %.2f", lateralThrust, longThrust))

                steerFLVal = steerFLVal + lateralThrust
                steerBLVal = steerBLVal + lateralThrust
                steerFRVal = steerFRVal - lateralThrust
                steerBRVal = steerBRVal - lateralThrust

                goVal = longThrust/3
                retroVal = -longThrust
            elseif brakeDamp then
                -- Otherwise apply braking forces to slow down
                if math.abs(lateralVelocity) > velocityThreshold then
                    lateralSign = lateralVelocity/math.abs(lateralVelocity)
                    steerFLVal = steerFLVal - (8 * lateralSign)
                    steerBLVal = steerBLVal - (8 * lateralSign)
                    steerFRVal = steerFRVal + (8 * lateralSign)
                    steerBRVal = steerBRVal + (8 * lateralSign)
                end

                if math.abs(longVelocity) > velocityThreshold then
                    longSign = longVelocity /math.abs(longVelocity)
                    goVal = -5 * longSign
                    retroVal = 15 * longSign
                end
            end
        end

        -- PITCH / ROLL STABILIZATION
        local initThrust = hoverThrust + altThrust
        local rollThrust = rollPID:update(0, roll, dt)
        local pitchThrust = pitchPID:update(0, pitch, dt)

        FLVal = round(initThrust + rollThrust - pitchThrust)
        FRVal = round(initThrust - rollThrust - pitchThrust)
        BRVal = round(initThrust - rollThrust + pitchThrust)
        BLVal = round(initThrust + rollThrust + pitchThrust)


        if powered == false then
            steerFLVal = 0
            steerFRVal = 0
            steerBLVal = 0
            steerBRVal = 0
            FLVal = 0
            FRVal = 0
            BLVal = 0
            BRVal = 0
            goVal = 0
            retroVal = 0
        end

        log(string.format("Autopilot: %s", autopilot and apPhase or "off"))
        log(string.format("Heading: %.2f->(%.2f)", headingDeg, headingHold))
        log(string.format("Velocity (lat,vert,long): (%.2f, %.2f, %.2f)", lateralVel.getVelocity(), altVel.getVelocity(), longVel.getVelocity()))
        log(string.format("Angular Velocity: %.2f", rotVelocity))
        log(string.format("(Steer) FL: %d, FR: %d, BL: %d, BR: %d", steerFLVal, steerFRVal, steerBLVal, steerBRVal))
        log(string.format("Acceleration: %d, Retro: %d", goVal, retroVal))

        log(string.format("Angles (pitch,roll): %.2f, %.2f", pitch, roll))
        log(string.format("SThrusts (pitch,roll): %.2f, %.2f", pitchThrust, rollThrust))
        log(string.format("Altitude: %d->(%d). Thrust: %.2f", alt, altHold, altThrust))
        log(string.format("FL: %d, FR: %d, BR: %d, BL: %d", FLVal, FRVal, BRVal, BLVal))
        log(string.format("Tank fill: %.2f B | %.2f%%", T.total, T.total/T.capacity * 100))
        log(string.format("Drain rate %.2f B/s", T.drainRate))
        log(string.format("Position: (%.2f, %.2f, %.2f)", x, y, z))
        log(string.format("Loop time: %.3f", dt))

        -- push telemetry to the touch console
        link.telemetry.thrusters.fp   = clamp(FLVal, 0, 15)
        link.telemetry.thrusters.fs   = clamp(FRVal, 0, 15)
        link.telemetry.thrusters.ap   = clamp(BLVal, 0, 15)
        link.telemetry.thrusters.as   = clamp(BRVal, 0, 15)
        link.telemetry.thrusters.vert = clamp(round(initThrust), 0, 15)
        link.telemetry.fuelPct   = (T and T.capacity and T.capacity > 0) and (T.total / T.capacity * 100) or 0
        link.telemetry.drainRate = (T and T.drainRate) or 0
        link.telemetry.pitch     = pitch
        link.telemetry.roll      = roll

        link.telemetry.holds.altTarget     = altHold
        link.telemetry.holds.headingTarget = headingHold
        link.telemetry.holds.posX          = xHold
        link.telemetry.holds.posZ          = zHold
        link.telemetry.holds.altActive     = altHoldActive
        link.telemetry.holds.rotActive     = rotHoldActive
        link.telemetry.holds.posActive     = posHoldActive

        link.telemetry.current.alt     = alt
        link.telemetry.current.heading = headingDeg
        link.telemetry.current.x       = x or link.telemetry.current.x
        link.telemetry.current.z       = z or link.telemetry.current.z

        tasks = {
            function()
                xtemp,ytemp,ztemp = gps.locate()
                if xtemp ~= nil and ytemp ~= nil and ztemp ~= nil then
                    x,y,z = xtemp,ytemp,ztemp
                end
            end,
            function() steerFL.setPower(steerFLVal) end,
            function() steerFR.setPower(steerFRVal) end,
            function() steerBR.setPower(steerBRVal) end,
            function() steerBL.setPower(steerBLVal) end,
        }
        for _, v in ipairs(FL) do
            table.insert(tasks, function() v.setPower(FLVal) end)
        end
        for _, v in ipairs(FR) do
            table.insert(tasks, function() v.setPower(FRVal) end)
        end
        for _, v in ipairs(BR) do
            table.insert(tasks, function() v.setPower(BRVal) end)
        end
        for _, v in ipairs(BL) do
            table.insert(tasks, function() v.setPower(BLVal) end)
        end
        for _, v in ipairs(go) do
            table.insert(tasks, function() v.setPower(goVal) end)
        end
        for _, v in ipairs(retro) do
            table.insert(tasks, function() v.setPower(retroVal) end)
        end
        parallel.waitForAll(
                table.unpack(tasks)
        )

        local endTime = os.clock()
        dt = endTime-startTime
    end
end

parallel.waitForAll(tanks.measure, mainLoop, gui.run)
