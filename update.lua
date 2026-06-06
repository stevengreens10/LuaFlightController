--[[
    update.lua -- pull the latest version of a program from pastebin

    Usage:
        update <program>      e.g. "update stable"

    Looks the program name up in the PROGRAMS map below to get its pastebin
    ID, deletes the existing "<name>.lua", then runs:
        pastebin get <ID> <name>.lua

    To add a program, add a "name = pastebinID" entry to PROGRAMS.
]]

-- program name -> pastebin ID  (fill these in with your real paste IDs)
local PROGRAMS = {
    stable          = "SC4f1Xgb",
    pid             = "r1CmNsA0",
    gui             = "f8Nh8uy7",
    update          = "4zATYPWY",
    tanks           = "TKm4wCg2",
    link            = "Wt2qGuBQ"
}

local args = { ... }
local name = args[1]

if not name then
    print("Usage: update <program>")
    print("Available programs:")
    for prog in pairs(PROGRAMS) do print("  " .. prog) end
    return
end

local id = PROGRAMS[name]
if not id then
    printError("Unknown program: " .. name)
    print("Available programs:")
    for prog in pairs(PROGRAMS) do print("  " .. prog) end
    return
end

local file = name .. ".lua"

-- remove the existing copy so pastebin get won't refuse to overwrite
if fs.exists(file) then
    print("Removing " .. file)
    fs.delete(file)
end

print("Downloading " .. file .. " (pastebin " .. id .. ")")
shell.run("pastebin", "get", id, file)
