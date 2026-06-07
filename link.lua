--[[
    link.lua -- shared bridge between the flight controller and the console UI

    stable.lua (the flight computer) launches gui.lua as a background task in
    the SAME Lua process, so the two halves don't need a modem -- they just read
    and write the fields of this one shared table. `require("link")` returns the
    same instance to everyone in the process.

    Direction of each field:
      telemetry.*  written by stable.lua, read by gui.lua   (flight -> console)
      command.*    written by gui.lua,    read by stable.lua (console -> flight)
]]

local function zeroPid() return { p = 0, i = 0, d = 0 } end

local link = {
    -- Flight controller -> console -------------------------------------------
    telemetry = {
        thrusters = {         -- corner lift power + common vertical, ~0-15
            fp = 0, fs = 0,   -- fore-port / fore-stbd
            ap = 0, as = 0,   -- aft-port  / aft-stbd
            vert = 0,         -- common lift command (hover + altitude)
        },
        fuelPct   = 0,        -- tank fill, 0-100
        drainRate = 0,        -- B/s
        pitch     = 0,        -- degrees
        roll      = 0,        -- degrees

        -- Current hold setpoints + whether the controller is actively driving
        -- thrusters to hold each one (i.e. the PID branch is running).
        holds = {
            altTarget     = 0, altActive = false,   -- altitude
            headingTarget = 0, rotActive = false,   -- heading / rotation
            posX = 0, posZ = 0, posActive = false,  -- horizontal position
        },

        -- Live measured state, so the console can show deviation from target.
        current = {
            alt     = 0,        -- altitude
            heading = 0,        -- degrees
            x = 0, z = 0,       -- horizontal position
        },
    },

    -- Console -> flight controller -------------------------------------------
    command = {
        autopilot = false,    -- engage flag (only acted on when target ~= nil)
        target    = nil,      -- { x =, y =, z = } destination, or nil

        -- Hold-mode switches from the Control tab. stable.lua maps these onto
        -- posStable / rotStable / brakeDamp each loop.
        modes = {
            posHold   = true,   -- horizontal position hold
            rotHold   = true,   -- heading hold
            brakeDamp = true,   -- velocity braking when over speed threshold
        },

        -- PID gains, keyed by the GUI's loop names. stable.lua adopts these
        -- whenever pidEpoch changes (bumped by gui.lua on save / startup).
        pidEpoch  = 0,
        pids      = {
            roll = zeroPid(), pitch = zeroPid(), alt = zeroPid(),
            lateral = zeroPid(), longitudinal = zeroPid(), heading = zeroPid(),
        },
    },
}

return link
