local tanks = { peripheral.find("create_connected:fluid_vessel") }

T = {}
T.total = 0
T.prevTotal = 0
T.lastCalled = 0
T.now = 0
T.capacity = 10656
T.drainRate = 0

function T.measure()
    while true do
        T.getTotal()
        T.calculate()
        sleep(1)
    end
end

function T.getTotal()
    T.prevTotal = T.total
    local total = 0
    local tankTasks = {}
    results = {}
    for k,v in ipairs(tanks) do
        table.insert(tankTasks,function()
            vTanks = v.tanks()
            if vTanks ~= nil and #vTanks == 1 and vTanks[1].amount ~= nil then
                table.insert(results, vTanks[1].amount)
            end
        end)
    end

    parallel.waitForAll(table.unpack(tankTasks))

    for _,v in ipairs(results) do
        total = total + (v/1000)
    end
    T.total = total
    return T.total
end

function T.calculate()
    local dt = os.clock() - T.lastCalled
    print(dt)
    local diff = T.total - T.prevTotal
    T.drainRate = diff/dt
    T.lastCalled = os.clock()
end

print(T.getTotal())

return T