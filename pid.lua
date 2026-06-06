-- pid.lua -- Reusable PID controller module for ComputerCraft

local PID = {}

PID.__index = PID

function PID.new(config)

    local self = setmetatable({}, PID)

    self.kp = config.kp or 0
    self.ki = config.ki or 0
    self.kd = config.kd or 0

    self.scale = config.scale or 1

    self.minOutput = config.minOutput or -1
    self.maxOutput = config.maxOutput or 1

    self.angularPID = config.angularPID or false

    self.integral = 0
    self.lastMeasurement = nil

    return self

end



function PID:reset()

    self.integral = 0
    self.previousError = 0
    self.lastMeasurement = nil

end



local function clamp(value, min, max)
    if value < min then return min
    elseif value > max then return max end
    return value
end

local function angleError(target, current)
    local err = (target - current) % 360
    if err > 180 then
        err = err - 360
    end
    return err
end

local function angleDelta(a, b)
    local d = (a - b) % 360
    if d > 180 then d = d - 360 end
    return d
end

function PID:update(target, current, dt)

    if dt <= 0 then return 0 end

    local err = target - current
    if self.angularPID then
        err = angleError(target, current)
    end

    -- Derivative on measurement (no setpoint kick)

    if self.lastMeasurement == nil then self.lastMeasurement = current end

    local derivative = -(current - self.lastMeasurement) / dt
    if self.angularPID then
        derivative = angleDelta(self.lastMeasurement, current) / dt
    end

    self.lastMeasurement = current

    -- Check saturation BEFORE integrating (clamp-on-saturation anti-windup)

    local tentative = (self.kp * err) + (self.ki * self.integral) + (self.kd * derivative)

    local tentativeOut = clamp(tentative / self.scale, self.minOutput, self.maxOutput)

    local saturatedHigh = tentativeOut >= self.maxOutput and err > 0

    local saturatedLow  = tentativeOut <= self.minOutput and err < 0

    if not (saturatedHigh or saturatedLow) then
        self.integral = self.integral + err * dt
    end

    local raw = (self.kp * err) + (self.ki * self.integral) + (self.kd * derivative)

    return clamp(raw / self.scale, self.minOutput, self.maxOutput)

end



return PID

