sim = require('sim')

function sysCall_init()
    sensor = sim.getObject('/Franka/connection/Basket_Model_V3/visionSensor')

    -- RGB threshold for detecting the red object
    RED_MIN = 150
    GREEN_MAX = 100
    BLUE_MAX = 100

    MIN_PIXELS = 20

    OUTPUT_INTERVAL = 0.1
    lastPrintTime = 0
    
    worldPos = nil
    
end

function getWorldPos()
    return worldPos
end

function sysCall_vision(inData)

    -- Get image and resolution
    local img, res = sim.getVisionSensorImg(sensor)
    local depthData = sim.getVisionSensorDepth(sensor, 1)

    local pixels = sim.unpackUInt8Table(img)
    local depths = sim.unpackFloatTable(depthData)

    local width = res[1]
    local height = res[2]

    -- Centroid calculation
    local M00 = 0
    local M10 = 0
    local M01 = 0

    -- Scan image
    for y = 0, height - 1 do
        for x = 0, width - 1 do

            local index = (y * width + x) * 3 + 1

            local r = pixels[index]
            local g = pixels[index + 1]
            local b = pixels[index + 2]

            -- RGB thresholding
            if r >= RED_MIN and
               g <= GREEN_MAX and
               b <= BLUE_MAX then

                -- Binary image pixel = 1
                M00 = M00 + 1
                M10 = M10 + x
                M01 = M01 + y

            end
        end
    end


    -- Object detected
    if M00 >= MIN_PIXELS then

        -- Image centroid (lecture image moments)
        local cx = M10 / M00
        local cy = M01 / M00

        -- Depth at centroid
        local pixelX = math.floor(cx)
        local pixelY = math.floor(cy)

        local depthIndex = pixelY * width + pixelX + 1
        local Zc = depths[depthIndex]


        -- Perspective camera model
        local viewAngle = inData.viewAngle

        -- Equivalent focal length in pixels
        local fy = height / (2 * math.tan(viewAngle / 2))
        local fx = fy


        -- Pixel origin at image center
        local u0 = width / 2
        local v0 = height / 2

        -- Convert pixel coordinates into camera coordinates
        local Xc = (cx - u0) * Zc / fx
        local Yc = (v0 - cy) * Zc / fy


        -- Camera coordinates
        local objectCamera = {Xc, Yc, Zc}


        -- Camera-to-world transformation matrix
        local cameraMatrix = sim.getObjectMatrix(
            sensor,
            sim.handle_world
        )

        -- Transform camera point to world coordinates
        local objectWorld = sim.multiplyVector(
            cameraMatrix,
            objectCamera
        )

        local Xw = objectWorld[1]
        local Yw = objectWorld[2]
        local Zw = objectWorld[3]
        
        if Zc and Zc > 0 and Zc < math.huge then
            worldPos = {Xw, Yw, Zw}
        end


        -- Output
        if sim.getSimulationTime() - lastPrintTime >= OUTPUT_INTERVAL then

            print(string.format(
                "OBJECT DETECTED | Pixel: (%.1f, %.1f) | Camera XYZ: (%.3f, %.3f, %.3f) m | World XYZ: (%.3f, %.3f, %.3f) m",
                cx, cy,
                Xc, Yc, Zc,
                Xw, Yw, Zw
            ))

            lastPrintTime = sim.getSimulationTime()
        end


    else

        if sim.getSimulationTime() - lastPrintTime >= 0.5 then
            print("No red object detected")
            lastPrintTime = sim.getSimulationTime()
        end

    end
    
end
