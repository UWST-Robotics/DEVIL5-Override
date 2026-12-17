#pragma once

#include "devils/devilLib/devils.h"
#include <algorithm>

// pros::ADILed strip(LED_PORT, LED_COUNT);
// strip.set_all(BLUE)

namespace devils
{
    class LedManager : public AsyncTask
    {
    private:
        char LED_PORT;
        int LED_COUNT;
        uint32_t COLOR;
        int led_delay = 100;
        int last_millis = 0;
        bool color_flag = false;
        bool animStarted = false;
        int step = 0;
        int currentLedIndex = 0;
        // Timer timer = Timer(0);

    public:
        LedManager(
            char LED_PORT, int LED_COUNT, uint32_t COLOR)
            : LED_PORT(LED_PORT), LED_COUNT(LED_COUNT), COLOR(COLOR)
        {
        }

        bool getAnimStarted()
        {
            return animStarted;
        }

        void startAnim()
        {
            if (animStarted == false)
                animStarted = true;
        }

        void onUpdate()
        {
            thomas_shelby();
        }

        void thomas_shelby()
        {
            pros::ADILed strip(LED_PORT, LED_COUNT);
            uint32_t color;
            // timer.setDuration(0.5f);
            int i = 0;

            if (!animStarted)
                return;

            if (color_flag)
            {
                color = COLOR;
            }
            else
            {
                color = 0xFFFFFF;
            }

            while (i < LED_COUNT)
            {
                if ((pros::millis() - last_millis) >= led_delay)
                {
                    strip.set_pixel(color, i);
                    last_millis = pros::millis();
                    i++;
                }
            }
            color_flag = !color_flag;
        }

        void sigma()
        {
            pros::ADILed strip(LED_PORT, LED_COUNT);
            uint32_t color = COLOR;
            strip.set_all(COLOR);
            // for (int i = 0; i < LED_COUNT; i++)
            // {
            //     strip.set_pixel(color, i);
            // }
        }
    };

}
