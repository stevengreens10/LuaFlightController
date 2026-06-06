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
    },

    -- Console -> flight controller -------------------------------------------
    command = {
        autopilot = false,    -- engage flag (only acted on when target ~= nil)
        target    = nil,      -- { x =, y =, z = } destination, or nil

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
