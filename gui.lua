--[[
    Ship console (Basalt 2 UI) -- TOUCH ONLY
    -------------------------------------------------
    Built for a monitor, which only takes touches (no keyboard). Every control
    is a button: numeric values use -/+ steppers with a selectable step size,
    and waypoint names use an on-screen tap keyboard.

    Tabs:
      - Status   : thruster-group power bars (0-16), tank fill %, drain rate,
                   plus a compact pitch/roll readout
      - Attitude : artificial-horizon instrument + numeric pitch/roll
      - Autopilot: destination picker + autopilot toggle, with an EDIT flow to
                   add / edit / remove / save waypoints (coords via steppers,
                   names via tap keyboard)
      - Tuning   : P/I/D gains for 6 control loops (alt, roll, pitch, heading,
                   lateral, longitudinal). Tap a loop, adjust with -/+, then
                   Reset (to last saved) or Save.

    PID gains and the waypoint list persist to disk in CONFIG_PATH and reload
    on startup (your in-code values below act as first-run defaults).

    Requires Basalt 2, FULL build:
        wget run https://basalt.madefor.cc/install.lua release full

    Layout assumes a 51-wide advanced (colour) monitor.
]]

local basalt = require("basalt")
local link = require("link")       -- shared bridge to the flight controller
local monitor = peripheral.find("monitor")

local CONFIG_PATH = "flight_console.cfg"

-- ----------------------------------------------------------------------------
-- Display model. Fed each tick from link.telemetry by refreshFromTelemetry().
-- ----------------------------------------------------------------------------
local thrusterGroups = {           -- power levels 0-16
    { name = "Fore-Port", level = 11 },
    { name = "Fore-Stbd", level = 13 },
    { name = "Aft-Port",  level = 9  },
    { name = "Aft-Stbd",  level = 12 },
    { name = "Vertical",  level = 7  },
}

local tank = { fillPct = 78, drainRate = 2.4 }   -- % and mB/t (dummy)
local attitude = { pitch = 0.0, roll = 0.0 }     -- degrees

local PID_ORDER = { "roll", "pitch", "alt", "lateral", "longitudinal", "heading" }
local PID_NAMES = {
    alt = "Altitude", roll = "Roll", pitch = "Pitch",
    heading = "Heading", lateral = "Lateral", longitudinal = "Longitud.",
}

local selectedIndex = nil   -- autopilot destination index
local autopilotOn   = false
local ROW_X, ROW_W  = 2, 47
local MAX_WP        = 8

-- ----------------------------------------------------------------------------
-- Persistence
-- ----------------------------------------------------------------------------
local function deepCopy(t)
    if type(t) ~= "table" then return t end
    local r = {}
    for k, v in pairs(t) do r[k] = deepCopy(v) end
    return r
end

local function round2(v) return math.floor(v * 100 + 0.5) / 100 end

local pidSaved, pidLive, waypoints, savedWaypoints

local function writeConfigData(data)
    local f = fs.open(CONFIG_PATH, "w")
    f.write(textutils.serialize(data))
    f.close()
end

local function loadConfig()
    if not fs.exists(CONFIG_PATH) then return nil end
    local f = fs.open(CONFIG_PATH, "r")
    local raw = f.readAll()
    f.close()
    local data = textutils.unserialize(raw or "")
    return (type(data) == "table") and data or nil
end

-- Written only when no config file exists yet: neutral gains (P=D=1, I=0) and
-- no destinations. Everything the console runs with otherwise comes from disk.
local function blankConfig()
    local pids = {}
    for _, k in ipairs(PID_ORDER) do pids[k] = { p = 1, i = 0, d = 1 } end
    return { pids = pids, waypoints = {} }
end

do
    local saved = loadConfig()
    if not saved then
        saved = blankConfig()
        writeConfigData(saved)
    end

    pidSaved = {}
    for _, k in ipairs(PID_ORDER) do
        local s = saved.pids and saved.pids[k]
        if type(s) == "table" then
            pidSaved[k] = { p = tonumber(s.p) or 1, i = tonumber(s.i) or 0, d = tonumber(s.d) or 1 }
        else
            pidSaved[k] = { p = 1, i = 0, d = 1 }
        end
    end
    pidLive = deepCopy(pidSaved)

    waypoints = (type(saved.waypoints) == "table") and deepCopy(saved.waypoints) or {}
    savedWaypoints = deepCopy(waypoints)
end

local function saveConfig()
    writeConfigData({ pids = pidSaved, waypoints = savedWaypoints })
end

-- Publish the saved gains to the flight controller. Bumping pidEpoch tells
-- stable.lua to adopt them on its next loop.
local function pushPids()
    for _, k in ipairs(PID_ORDER) do
        link.command.pids[k] = { p = pidSaved[k].p, i = pidSaved[k].i, d = pidSaved[k].d }
    end
    link.command.pidEpoch = link.command.pidEpoch + 1
end

-- ----------------------------------------------------------------------------
-- Helpers
-- ----------------------------------------------------------------------------
local function powerColor(level)
    if level >= 15 then return colors.red
    elseif level >= 12 then return colors.orange
    else return colors.lime end
end

local function attColor(angle)
    local a = math.abs(angle)
    if a >= 20 then return colors.red
    elseif a >= 10 then return colors.orange
    else return colors.lime end
end

local function fmtDeg(v) return string.format("%+.1f", v) end

local function formatRow(wp, selected)
    local marker = selected and ">" or " "
    local left   = marker .. " " .. wp.name
    local coords = string.format("X%d Y%d Z%d", wp.x, wp.y, wp.z)
    local gap    = ROW_W - #left - #coords
    if gap < 1 then gap = 1 end
    if #left + #coords + gap > ROW_W then
        left = left:sub(1, ROW_W - #coords - 1)
        gap = 1
    end
    return left .. string.rep(" ", gap) .. coords
end

local function coordString(wp)
    return string.format("X%d  Y%d  Z%d", wp.x, wp.y, wp.z)
end

-- ----------------------------------------------------------------------------
-- Root + tab control
-- ----------------------------------------------------------------------------
local main = basalt.getMainFrame():setTerm(monitor)
main:setBackground(colors.black)

local w, h = term.getSize()
local PARK_X = w + 5   -- off-screen parking spot used to hide widgets

local tabs = main:addTabControl({
    x = 1, y = 1, width = w, height = h,
    headerBackground    = colors.gray,
    activeTabBackground = colors.black,
    activeTabTextColor  = colors.white,
})

-- ============================================================================
-- TAB 1: STATUS
-- ============================================================================
local statusTab = tabs:newTab("Status")
statusTab:addLabel({ x = 2, y = 2, text = "Thrusters (0-15)", foreground = colors.cyan })

local thrusterBars, thrusterVals = {}, {}
for i, g in ipairs(thrusterGroups) do
    local row = 2 + i
    statusTab:addLabel({ x = 2, y = row, text = g.name, foreground = colors.white })
    thrusterBars[i] = statusTab:addProgressBar({
        x = 12, y = row, width = 15, height = 1,
        progress = math.floor(g.level / 15 * 100 + 0.5),
        progressColor = powerColor(g.level), background = colors.gray,
    })
    thrusterVals[i] = statusTab:addLabel({
        x = 29, y = row, text = string.format("%2d/15", g.level), foreground = colors.lightGray,
    })
end

statusTab:addLabel({ x = 2, y = 9,  text = "Fuel", foreground = colors.cyan })
statusTab:addLabel({ x = 2, y = 10, text = "Tank", foreground = colors.white })
local tankBar = statusTab:addProgressBar({
    x = 12, y = 10, width = 15, height = 1,
    progress = math.floor(tank.fillPct + 0.5),
    progressColor = colors.lime, background = colors.gray, showPercentage = true,
})
local drainLabel = statusTab:addLabel({
    x = 2, y = 12, text = string.format("Drain rate: %.2f B/s", tank.drainRate),
    foreground = colors.white,
})

statusTab:addLabel({ x = 2, y = 14, text = "Attitude", foreground = colors.cyan })
local statusAtt = statusTab:addLabel({ x = 2, y = 15, text = "Pitch +0.0   Roll +0.0", foreground = colors.lime })

local function refreshStatus()
    for i, g in ipairs(thrusterGroups) do
        thrusterBars[i]:setProgress(math.floor(g.level / 15 * 100 + 0.5))
        thrusterBars[i]:setProgressColor(powerColor(g.level))
        thrusterVals[i]:setText(string.format("%2d/15", g.level))
    end
    tankBar:setProgress(math.floor(tank.fillPct + 0.5))
    if tank.fillPct <= 15 then tankBar:setProgressColor(colors.red)
    elseif tank.fillPct <= 35 then tankBar:setProgressColor(colors.orange)
    else tankBar:setProgressColor(colors.lime) end
    drainLabel:setText(string.format("Drain rate: %.2f B/s", tank.drainRate))
end

-- Hold panel (right column): current vs target for each held axis. The LED
-- shows whether the controller is actively holding, and the current value is
-- tinted by how far it has deviated from the setpoint.
statusTab:addLabel({ x = 36, y = 2, text = "Hold  now/tgt", foreground = colors.cyan })
statusTab:addLabel({ x = 36, y = 3, text = "Alt", foreground = colors.white })
statusTab:addLabel({ x = 36, y = 4, text = "Rot", foreground = colors.white })
statusTab:addLabel({ x = 36, y = 5, text = "Pos", foreground = colors.white })

local holdLed = {
    alt = statusTab:addLabel({ x = 40, y = 3, text = "  ", background = colors.gray }),
    rot = statusTab:addLabel({ x = 40, y = 4, text = "  ", background = colors.gray }),
    pos = statusTab:addLabel({ x = 40, y = 5, text = "  ", background = colors.gray }),
}
local altVal = statusTab:addLabel({ x = 43, y = 3, text = "-", foreground = colors.lightGray })
local rotVal = statusTab:addLabel({ x = 43, y = 4, text = "-", foreground = colors.lightGray })
local posNow = statusTab:addLabel({ x = 43, y = 5, text = "-", foreground = colors.lightGray })
local posTgt = statusTab:addLabel({ x = 43, y = 6, text = "-",  foreground = colors.gray })
statusTab:addLabel({ x = 36, y = 8, text = "green=holding", foreground = colors.gray })

local function roundInt(v) return math.floor(v + 0.5) end

local function devColor(dev, warn, bad)
    if dev >= bad then return colors.red
    elseif dev >= warn then return colors.orange
    else return colors.lime end
end

local function angDiff(a, b)
    local d = (a - b) % 360
    if d > 180 then d = d - 360 end
    return math.abs(d)
end

local function refreshHolds()
    local hd, cu = link.telemetry.holds, link.telemetry.current

    holdLed.alt:setBackground(hd.altActive and colors.lime or colors.gray)
    holdLed.rot:setBackground(hd.rotActive and colors.lime or colors.gray)
    holdLed.pos:setBackground(hd.posActive and colors.lime or colors.gray)

    altVal:setText(string.format("%d/%d", roundInt(cu.alt), roundInt(hd.altTarget)))
    altVal:setForeground(devColor(math.abs(cu.alt - hd.altTarget), 5, 20))

    rotVal:setText(string.format("%d/%d", roundInt(cu.heading), roundInt(hd.headingTarget)))
    rotVal:setForeground(devColor(angDiff(cu.heading, hd.headingTarget), 5, 20))

    posNow:setText(string.format("%d,%d", roundInt(cu.x), roundInt(cu.z)))
    local dx, dz = cu.x - hd.posX, cu.z - hd.posZ
    posNow:setForeground(devColor(math.sqrt(dx * dx + dz * dz), 5, 25))
    posTgt:setText(string.format(">%d,%d", roundInt(hd.posX), roundInt(hd.posZ)))
end

-- ============================================================================
-- TAB 2: CONTROL  (hold-mode switches)
-- ============================================================================
local ctrlTab = tabs:newTab("Control")
ctrlTab:addLabel({ x = 2, y = 1, text = "Flight hold modes", foreground = colors.cyan })

local modeDefs = {
    { key = "posHold",   label = "Positional hold" },
    { key = "rotHold",   label = "Rotational hold" },
    { key = "brakeDamp", label = "Brake dampening" },
}
local modeBtns, modeLabel = {}, {}

local function refreshModeBtn(key)
    local on = link.command.modes[key]
    modeBtns[key]:setText(string.format(" %-16s%s ", modeLabel[key] .. ":", on and "ON " or "OFF"))
    if on then modeBtns[key]:setBackground(colors.lime); modeBtns[key]:setForeground(colors.black)
    else       modeBtns[key]:setBackground(colors.gray); modeBtns[key]:setForeground(colors.lightGray) end
end

for i, d in ipairs(modeDefs) do
    modeLabel[d.key] = d.label
    modeBtns[d.key] = ctrlTab:addButton({
        x = 2, y = 1 + i * 2, width = 24, height = 1, text = "",
        background = colors.gray, foreground = colors.white,
    }):onClick(function()
        link.command.modes[d.key] = not link.command.modes[d.key]
        refreshModeBtn(d.key)
    end)
end

ctrlTab:addLabel({ x = 2, y = 9,  text = "Off disables that hold loop.", foreground = colors.gray })
ctrlTab:addLabel({ x = 2, y = 10, text = "Autopilot forces pos + rot on.", foreground = colors.gray })

for _, d in ipairs(modeDefs) do refreshModeBtn(d.key) end

-- ============================================================================
-- TAB 3: ATTITUDE
-- ============================================================================
local attTab = tabs:newTab("Attitude")
attTab:addLabel({ x = 2, y = 1, text = "Artificial horizon (degrees)", foreground = colors.cyan })

local HZ_W, HZ_H = 31, 13
local HZ_X = math.floor((w - HZ_W) / 2) + 1
local horizon = attTab:addDisplay({ x = HZ_X, y = 3, width = HZ_W, height = HZ_H })

local SKY = colors.toBlit(colors.lightBlue)
local GND = colors.toBlit(colors.brown)
local LINE = colors.toBlit(colors.white)

local function drawHorizon(pitch, roll)
    local win = horizon:getWindow()
    local cx, cy = (HZ_W + 1) / 2, (HZ_H + 1) / 2
    local slope = math.tan(math.rad(roll)) * 0.5
    local pitchShift = pitch * (HZ_H / 2) / 30
    for y = 1, HZ_H do
        local t, b = {}, {}
        for x = 1, HZ_W do
            local hy = cy + pitchShift + slope * (x - cx)
            local cell
            if y < hy - 0.5 then cell = SKY
            elseif y > hy + 0.5 then cell = GND
            else cell = LINE end
            t[x] = " "; b[x] = cell
        end
        win.setCursorPos(1, y)
        win.blit(table.concat(t), string.rep("0", HZ_W), table.concat(b))
    end
    horizon:write(cx - 5, cy, "===", colors.yellow, colors.black)
    horizon:write(cx - 1, cy, "-o-", colors.yellow, colors.black)
    horizon:write(cx + 3, cy, "===", colors.yellow, colors.black)
end

local attPitchLabel = attTab:addLabel({ x = HZ_X,      y = HZ_H + 4, text = "Pitch +0.0", foreground = colors.lime })
local attRollLabel  = attTab:addLabel({ x = HZ_X + 14, y = HZ_H + 4, text = "Roll +0.0",  foreground = colors.lime })

local function refreshAttitude()
    drawHorizon(attitude.pitch, attitude.roll)
    attPitchLabel:setText("Pitch " .. fmtDeg(attitude.pitch)); attPitchLabel:setForeground(attColor(attitude.pitch))
    attRollLabel:setText("Roll " .. fmtDeg(attitude.roll));    attRollLabel:setForeground(attColor(attitude.roll))
    statusAtt:setText(string.format("Pitch %s   Roll %s", fmtDeg(attitude.pitch), fmtDeg(attitude.roll)))
    statusAtt:setForeground(attColor(math.max(math.abs(attitude.pitch), math.abs(attitude.roll))))
end

-- ============================================================================
-- TAB 4: AUTOPILOT  (touch-only edit flow)
--   Screens (one shown at a time, others parked off-screen):
--     nav   : pick a destination, engage autopilot
--     list  : tap a row to edit it; Add / Save / Done
--     field : edit one waypoint -- name (keyboard), X/Y/Z (steppers)
--     keys  : on-screen tap keyboard for the name
-- ============================================================================
local apTab = tabs:newTab("Autopilot")

local LIST_Y = 5

-- forward declarations
local refreshRows, selectWaypoint, updateToggle, showApScreen
local loadFieldEditor, refreshCoordSteps, openKeyboard, refreshKbBuffer

local apScreen   = "nav"
local fieldIndex = nil          -- waypoint being field-edited
local coordStep  = 10
local nameBuffer = ""

-- home-position registry so we can park/show whole groups
local apHome = {}
local function apPlace(e, x, y) apHome[e] = { x = x, y = y }; e:setPosition(x, y); return e end
local function apShow(group, vis)
    for _, e in ipairs(group) do
        local hm = apHome[e]
        e:setPosition(vis and hm.x or PARK_X, hm.y)
    end
end

-- always-visible top bar -----------------------------------------------------
apTab:addLabel({ x = 2, y = 2, text = "Autopilot", foreground = colors.white })
local statusLabel = apTab:addLabel({ x = ROW_X + ROW_W - 7, y = 2, text = "STANDBY", foreground = colors.lightGray })

local editBtn = apPlace(apTab:addButton({
    width = 6, height = 1, text = " Edit ", background = colors.gray, foreground = colors.white,
}), 2, LIST_Y + MAX_WP)
editBtn:onClick(function()
    if apScreen == "nav" then showApScreen("list")
    elseif apScreen == "list" then showApScreen("nav") end
end)
local destLabel = apPlace(apTab:addLabel({ text = "Destinations", foreground = colors.lightGray }), ROW_X, 4)

-- waypoint rows (shared by nav + list screens) -------------------------------
local rowButtons = {}
for i = 1, MAX_WP do
    rowButtons[i] = apTab:addButton({
        x = ROW_X, y = LIST_Y + i - 1, width = ROW_W, height = 1, text = "",
        background = colors.gray, foreground = colors.lightGray,
    }):onClick(function()
        if i > #waypoints then return end
        if apScreen == "nav" then
            selectWaypoint(i)
        elseif apScreen == "list" then
            fieldIndex = i
            showApScreen("field")
        end
    end)
end

refreshRows = function()
    local hot = (apScreen == "list") and fieldIndex or selectedIndex
    for i = 1, MAX_WP do
        local btn = rowButtons[i]
        if i <= #waypoints then
            btn:setPosition(ROW_X, LIST_Y + i - 1)
            btn:setText(formatRow(waypoints[i], i == hot))
            btn:setBackground(i == hot and colors.blue or colors.gray)
            btn:setForeground(i == hot and colors.white or colors.lightGray)
        else
            btn:setPosition(PARK_X, LIST_Y + i - 1)
            btn:setText("")
        end
    end
end
local function parkRows()
    for i = 1, MAX_WP do rowButtons[i]:setPosition(PARK_X, LIST_Y + i - 1) end
end

-- nav screen widgets ---------------------------------------------------------
local targetLabel = apPlace(apTab:addLabel({ text = "Target: none", foreground = colors.gray }), 2, 14)
local toggleBtn = apPlace(apTab:addButton({
    width = 16, height = 1, text = " AUTOPILOT: OFF ", background = colors.gray, foreground = colors.lightGray,
}), 2, 15)
toggleBtn:onClick(function()
    if apScreen ~= "nav" then return end
    if selectedIndex == nil or waypoints[selectedIndex] == nil then return end
    autopilotOn = not autopilotOn
    updateToggle()
    -- HOOK: if autopilotOn then nav.setTarget(waypoints[selectedIndex]) else nav.clearTarget() end
end)
local navHint = apPlace(apTab:addLabel({ text = "Tap a destination, then toggle autopilot.", foreground = colors.gray }), 2, 16)
local navGroup = { targetLabel, toggleBtn, navHint }

selectWaypoint = function(i)
    selectedIndex = i
    local wp = waypoints[i]
    targetLabel:setText("Target: " .. wp.name .. "   " .. coordString(wp))
    targetLabel:setForeground(colors.white)
    refreshRows()
    updateToggle()
end

updateToggle = function()
    if selectedIndex == nil or waypoints[selectedIndex] == nil then
        toggleBtn:setText(" AUTOPILOT: OFF "); toggleBtn:setBackground(colors.gray); toggleBtn:setForeground(colors.lightGray)
        statusLabel:setText("STANDBY"); statusLabel:setForeground(colors.lightGray)
    elseif autopilotOn then
        toggleBtn:setText(" AUTOPILOT: ON  "); toggleBtn:setBackground(colors.lime); toggleBtn:setForeground(colors.black)
        statusLabel:setText("ENGAGED"); statusLabel:setForeground(colors.lime)
    else
        toggleBtn:setText(" AUTOPILOT: OFF "); toggleBtn:setBackground(colors.gray); toggleBtn:setForeground(colors.white)
        statusLabel:setText("STANDBY"); statusLabel:setForeground(colors.lightGray)
    end

    -- push engage state + destination to the flight controller
    if autopilotOn and selectedIndex and waypoints[selectedIndex] then
        local wp = waypoints[selectedIndex]
        link.command.target    = { x = wp.x, y = wp.y, z = wp.z }
        link.command.autopilot = true
    else
        link.command.autopilot = false
    end
end

-- list screen widgets --------------------------------------------------------
local addBtn = apPlace(apTab:addButton({
    width = 7, height = 1, text = " +Add ", background = colors.green, foreground = colors.white,
}), 18, 4)
addBtn:onClick(function()
    if #waypoints >= MAX_WP then return end
    waypoints[#waypoints + 1] = { name = "New waypoint", x = 0, y = 64, z = 0 }
    fieldIndex = #waypoints
    showApScreen("field")
end)
local saveListBtn = apPlace(apTab:addButton({
    width = 7, height = 1, text = " Save ", background = colors.blue, foreground = colors.white,
}), 26, 4)
local listHint = apPlace(apTab:addLabel({ text = "Tap a row to edit it.", foreground = colors.gray }), 2, 14)
local listSavedLabel = apPlace(apTab:addLabel({ text = "", foreground = colors.lime }), 2, 15)
saveListBtn:onClick(function()
    savedWaypoints = deepCopy(waypoints)
    saveConfig()
    listSavedLabel:setText("Saved " .. #waypoints .. " waypoints to disk.")
end)
local listGroup = { addBtn, saveListBtn, listHint, listSavedLabel }

-- field screen widgets (roomy; list is hidden here) --------------------------
local fieldBack = apPlace(apTab:addButton({
    width = 7, height = 1, text = " Back ", background = colors.gray, foreground = colors.white,
}), 2, 4)
fieldBack:onClick(function() showApScreen("list") end)
local fieldDelete = apPlace(apTab:addButton({
    width = 9, height = 1, text = " Delete ", background = colors.red, foreground = colors.white,
}), 10, 4)
fieldDelete:onClick(function()
    if not fieldIndex or not waypoints[fieldIndex] then return end
    table.remove(waypoints, fieldIndex)
    if selectedIndex then
        if selectedIndex == fieldIndex then selectedIndex = nil; autopilotOn = false
        elseif selectedIndex > fieldIndex then selectedIndex = selectedIndex - 1 end
    end
    fieldIndex = nil
    showApScreen("list")
end)

local fieldTitle = apPlace(apTab:addLabel({ text = "", foreground = colors.cyan }), 2, 6)

local fNameLabel = apPlace(apTab:addLabel({ text = "Name", foreground = colors.lightGray }), 2, 8)
local fNameVal   = apPlace(apTab:addLabel({ text = "", foreground = colors.white }), 7, 8)
local fRename    = apPlace(apTab:addButton({
    width = 10, height = 1, text = " Rename.. ", background = colors.gray, foreground = colors.white,
}), 32, 8)
fRename:onClick(function() openKeyboard() end)

local fStepLabel = apPlace(apTab:addLabel({ text = "Step", foreground = colors.lightGray }), 2, 10)
local COORD_STEPS = { 1, 10, 100 }
local coordStepBtns = {}
do
    local x = 8
    for _, s in ipairs(COORD_STEPS) do
        local lbl = tostring(s)
        local b = apPlace(apTab:addButton({
            width = #lbl + 2, height = 1, text = " " .. lbl .. " ",
            background = colors.gray, foreground = colors.lightGray,
        }), x, 10)
        b:onClick(function() coordStep = s; refreshCoordSteps() end)
        coordStepBtns[s] = b
        x = x + #lbl + 3
    end
end
refreshCoordSteps = function()
    for _, s in ipairs(COORD_STEPS) do
        local b = coordStepBtns[s]
        if s == coordStep then b:setBackground(colors.lime); b:setForeground(colors.black)
        else b:setBackground(colors.gray); b:setForeground(colors.lightGray) end
    end
end

local coordVal = {}
local fieldGroup = { fieldBack, fieldDelete, fieldTitle, fNameLabel, fNameVal, fRename, fStepLabel }
for _, b in pairs(coordStepBtns) do fieldGroup[#fieldGroup + 1] = b end

local function adjustCoord(axis, dir)
    if not fieldIndex or not waypoints[fieldIndex] then return end
    waypoints[fieldIndex][axis] = waypoints[fieldIndex][axis] + dir * coordStep
    coordVal[axis]:setText(string.format("%d", waypoints[fieldIndex][axis]))
end

do
    local axes = { { "x", "X", 12 }, { "y", "Y", 13 }, { "z", "Z", 14 } }
    for _, a in ipairs(axes) do
        local axis, label, ry = a[1], a[2], a[3]
        local lab = apPlace(apTab:addLabel({ text = label, foreground = colors.white }), 2, ry)
        local val = apPlace(apTab:addLabel({ text = "0", foreground = colors.cyan }), 4, ry)
        local minus = apPlace(apTab:addButton({
            width = 7, height = 1, text = "   -   ", background = colors.gray, foreground = colors.white,
        }), 13, ry)
        local plus = apPlace(apTab:addButton({
            width = 7, height = 1, text = "   +   ", background = colors.gray, foreground = colors.white,
        }), 21, ry)
        minus:onClick(function() adjustCoord(axis, -1) end)
        plus:onClick(function() adjustCoord(axis, 1) end)
        coordVal[axis] = val
        for _, e in ipairs({ lab, val, minus, plus }) do fieldGroup[#fieldGroup + 1] = e end
    end
end

loadFieldEditor = function()
    local wp = fieldIndex and waypoints[fieldIndex]
    if wp then
        fieldTitle:setText("Waypoint #" .. fieldIndex)
        fNameVal:setText(wp.name)
        coordVal.x:setText(string.format("%d", wp.x))
        coordVal.y:setText(string.format("%d", wp.y))
        coordVal.z:setText(string.format("%d", wp.z))
    else
        fieldTitle:setText("No waypoint")
        fNameVal:setText("-")
        coordVal.x:setText("0"); coordVal.y:setText("0"); coordVal.z:setText("0")
    end
    refreshCoordSteps()
end

-- keyboard screen widgets ----------------------------------------------------
local kbTitle  = apPlace(apTab:addLabel({ text = "Rename -- tap to type", foreground = colors.cyan }), 2, 4)
local kbBuffer = apPlace(apTab:addLabel({ text = "", foreground = colors.white }), 2, 6)
local keysGroup = { kbTitle, kbBuffer }

refreshKbBuffer = function() kbBuffer:setText("> " .. nameBuffer .. "_") end

local function addChar(c)
    if #nameBuffer < ROW_W - 4 then nameBuffer = nameBuffer .. c; refreshKbBuffer() end
end

local kbRows = { "QWERTYUIOP", "ASDFGHJKL", "ZXCVBNM", "0123456789" }
do
    local ys = { 8, 9, 10, 12 }
    for r, rowStr in ipairs(kbRows) do
        local y = ys[r]
        for ci = 1, #rowStr do
            local c = rowStr:sub(ci, ci)
            local x = 2 + (ci - 1) * 4
            local b = apPlace(apTab:addButton({
                width = 3, height = 1, text = " " .. c .. " ",
                background = colors.gray, foreground = colors.white,
            }), x, y)
            b:onClick(function() addChar(c) end)
            keysGroup[#keysGroup + 1] = b
        end
    end
end

local kbSpace = apPlace(apTab:addButton({
    width = 7, height = 1, text = "Space", background = colors.gray, foreground = colors.white,
}), 2, 14)
kbSpace:onClick(function() addChar(" ") end)
local kbBack = apPlace(apTab:addButton({
    width = 6, height = 1, text = "Back", background = colors.gray, foreground = colors.white,
}), 10, 14)
kbBack:onClick(function() nameBuffer = nameBuffer:sub(1, #nameBuffer - 1); refreshKbBuffer() end)
local kbClear = apPlace(apTab:addButton({
    width = 7, height = 1, text = "Clear", background = colors.gray, foreground = colors.white,
}), 17, 14)
kbClear:onClick(function() nameBuffer = ""; refreshKbBuffer() end)
local kbOk = apPlace(apTab:addButton({
    width = 6, height = 1, text = " OK ", background = colors.green, foreground = colors.white,
}), 2, 15)
kbOk:onClick(function()
    if fieldIndex and waypoints[fieldIndex] then
        local nm = nameBuffer
        nm = nm:gsub("^%s+", ""):gsub("%s+$", "")
        waypoints[fieldIndex].name = (nm ~= "") and nm or "Waypoint"
    end
    showApScreen("field")
end)
local kbCancel = apPlace(apTab:addButton({
    width = 8, height = 1, text = " Cancel ", background = colors.gray, foreground = colors.white,
}), 9, 15)
kbCancel:onClick(function() showApScreen("field") end)
for _, e in ipairs({ kbSpace, kbBack, kbClear, kbOk, kbCancel }) do keysGroup[#keysGroup + 1] = e end

openKeyboard = function()
    nameBuffer = (fieldIndex and waypoints[fieldIndex]) and waypoints[fieldIndex].name or ""
    refreshKbBuffer()
    showApScreen("keys")
end

-- screen manager -------------------------------------------------------------
showApScreen = function(name)
    apScreen = name
    apShow(navGroup, false); apShow(listGroup, false); apShow(fieldGroup, false); apShow(keysGroup, false)

    if name == "nav" or name == "list" then refreshRows() else parkRows() end

    -- top bar: Edit button + Destinations label shown only on nav/list
    local topVis = (name == "nav" or name == "list")
    editBtn:setPosition(topVis and apHome[editBtn].x or PARK_X, apHome[editBtn].y)
    destLabel:setPosition(topVis and apHome[destLabel].x or PARK_X, apHome[destLabel].y)

    if name == "nav" then
        apShow(navGroup, true)
        editBtn:setText(" Edit ")
        if selectedIndex and waypoints[selectedIndex] then
            local wp = waypoints[selectedIndex]
            targetLabel:setText("Target: " .. wp.name .. "   " .. coordString(wp)); targetLabel:setForeground(colors.white)
        else
            selectedIndex = nil; autopilotOn = false
            targetLabel:setText("Target: none"); targetLabel:setForeground(colors.gray)
        end
        updateToggle()
    elseif name == "list" then
        apShow(listGroup, true)
        listSavedLabel:setText("")
        editBtn:setText(" Done ")
    elseif name == "field" then
        apShow(fieldGroup, true)
        loadFieldEditor()
    elseif name == "keys" then
        apShow(keysGroup, true)
        refreshKbBuffer()
    end
end

showApScreen("nav")

-- ============================================================================
-- TAB 5: TUNING  (touch steppers)
-- ============================================================================
local tuneTab = tabs:newTab("Tuning")
tuneTab:addLabel({ x = 2, y = 1, text = "PID tuning  (* = unsaved)", foreground = colors.cyan })

local selectedPid = nil
local pidStep     = 0.1

local function pidDirty(k)
    local l, s = pidLive[k], pidSaved[k]
    return l.p ~= s.p or l.i ~= s.i or l.d ~= s.d
end

local pidRowBtns = {}
local pidEditLabel, pidPVal, pidIVal, pidDVal, pidSaveBtn
local pidStepBtns = {}
local PID_STEPS = { 0.01, 0.1, 1 }

local function pidRowText(k)
    local l = pidLive[k]
    local star = pidDirty(k) and "*" or " "
    return string.format("%s%-10s P%5.2f I%5.2f D%5.2f", star, PID_NAMES[k], l.p, l.i, l.d)
end

local function refreshPidList()
    for i, k in ipairs(PID_ORDER) do
        local b = pidRowBtns[k]
        b:setText(pidRowText(k))
        local sel = (k == selectedPid)
        b:setBackground(sel and colors.blue or colors.gray)
        b:setForeground(sel and colors.white or colors.lightGray)
    end
end

local function refreshPidSteps()
    for _, s in ipairs(PID_STEPS) do
        local b = pidStepBtns[s]
        if s == pidStep then b:setBackground(colors.lime); b:setForeground(colors.black)
        else b:setBackground(colors.gray); b:setForeground(colors.lightGray) end
    end
end

local function refreshPidEditor()
    if selectedPid then
        local l = pidLive[selectedPid]
        pidEditLabel:setText("Edit: " .. PID_NAMES[selectedPid])
        pidEditLabel:setForeground(colors.white)
        pidPVal:setText(string.format("%6.2f", l.p))
        pidIVal:setText(string.format("%6.2f", l.i))
        pidDVal:setText(string.format("%6.2f", l.d))
        if pidDirty(selectedPid) then pidSaveBtn:setBackground(colors.orange); pidSaveBtn:setForeground(colors.black)
        else pidSaveBtn:setBackground(colors.gray); pidSaveBtn:setForeground(colors.lightGray) end
    else
        pidEditLabel:setText("Tap a loop above to edit")
        pidEditLabel:setForeground(colors.gray)
        pidPVal:setText("  --  "); pidIVal:setText("  --  "); pidDVal:setText("  --  ")
        pidSaveBtn:setBackground(colors.gray); pidSaveBtn:setForeground(colors.lightGray)
    end
end

local function adjustPid(field, dir)
    if not selectedPid then return end
    local v = round2(pidLive[selectedPid][field] + dir * pidStep)
    if v < 0 then v = 0 end
    pidLive[selectedPid][field] = v
    refreshPidList(); refreshPidEditor()
end

-- list rows
for i, k in ipairs(PID_ORDER) do
    pidRowBtns[k] = tuneTab:addButton({
        x = 2, y = 2 + i, width = 34, height = 1, text = "",
        background = colors.gray, foreground = colors.lightGray,
    }):onClick(function() selectedPid = k; refreshPidList(); refreshPidEditor() end)
end

-- editor
pidEditLabel = tuneTab:addLabel({ x = 2, y = 9, text = "", foreground = colors.gray })
tuneTab:addLabel({ x = 2, y = 10, text = "Step", foreground = colors.lightGray })
do
    local x = 8
    for _, s in ipairs(PID_STEPS) do
        local lbl = (s == 1) and "1.0" or tostring(s)
        local b = tuneTab:addButton({
            x = x, y = 10, width = #lbl + 2, height = 1, text = " " .. lbl .. " ",
            background = colors.gray, foreground = colors.lightGray,
        }):onClick(function() pidStep = s; refreshPidSteps() end)
        pidStepBtns[s] = b
        x = x + #lbl + 3
    end
end

local function pidParamLine(label, ry, field)
    tuneTab:addLabel({ x = 2, y = ry, text = label, foreground = colors.white })
    local val = tuneTab:addLabel({ x = 5, y = ry, text = "  --  ", foreground = colors.cyan })
    tuneTab:addButton({ x = 13, y = ry, width = 7, height = 1, text = "   -   ",
                        background = colors.gray, foreground = colors.white }):onClick(function() adjustPid(field, -1) end)
    tuneTab:addButton({ x = 21, y = ry, width = 7, height = 1, text = "   +   ",
                        background = colors.gray, foreground = colors.white }):onClick(function() adjustPid(field, 1) end)
    return val
end

pidPVal = pidParamLine("P", 12, "p")
pidIVal = pidParamLine("I", 13, "i")
pidDVal = pidParamLine("D", 14, "d")

tuneTab:addButton({ x = 2, y = 16, width = 9, height = 1, text = " Reset ",
                    background = colors.gray, foreground = colors.white }):onClick(function()
    if not selectedPid then return end
    pidLive[selectedPid] = { p = pidSaved[selectedPid].p, i = pidSaved[selectedPid].i, d = pidSaved[selectedPid].d }
    refreshPidList(); refreshPidEditor()
end)
pidSaveBtn = tuneTab:addButton({ x = 12, y = 16, width = 8, height = 1, text = " Save ",
                                 background = colors.gray, foreground = colors.lightGray }):onClick(function()
    if not selectedPid then return end
    pidSaved[selectedPid] = { p = pidLive[selectedPid].p, i = pidLive[selectedPid].i, d = pidLive[selectedPid].d }
    saveConfig()
    pushPids()                  -- apply the new gains to the live control loop
    refreshPidList(); refreshPidEditor()
end)

refreshPidList(); refreshPidSteps(); refreshPidEditor()

-- ============================================================================
-- Live telemetry bridge
-- ============================================================================
local function refreshFromTelemetry()
    local t = link.telemetry
    thrusterGroups[1].level = t.thrusters.fp
    thrusterGroups[2].level = t.thrusters.fs
    thrusterGroups[3].level = t.thrusters.ap
    thrusterGroups[4].level = t.thrusters.as
    thrusterGroups[5].level = t.thrusters.vert
    tank.fillPct   = t.fuelPct
    tank.drainRate = t.drainRate
    attitude.pitch = t.pitch
    attitude.roll  = t.roll
    refreshStatus()
    refreshHolds()
    refreshAttitude()
end

pushPids()                  -- seed the flight loop with the GUI's saved gains
refreshFromTelemetry()

-- Launched in the background by stable.lua. Pumps telemetry into the widgets
-- and then hands control to Basalt's event loop (blocking).
local function run()
    basalt.schedule(function()
        while true do
            sleep(0.2)
            refreshFromTelemetry()
        end
    end)
    basalt.run()
end

return { run = run }