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
        // Timer timer = Timer(0);

    public:
        LedManager(
            char LED_PORT, int LED_COUNT, uint32_t COLOR)
            : LED_PORT(LED_PORT), LED_COUNT(LED_COUNT), COLOR(COLOR)
        {
        }

        void thomas_shelby()
        {
            pros::ADILed strip(LED_PORT, LED_COUNT);
            bool flag = false;
            uint32_t color;
            // timer.setDuration(0.5f);

            while (true)
            {
                if (flag)
                {
                    color = COLOR;
                }
                else
                {
                    color = 0xFFFFFF;
                }
                for (int i = 0; i < LED_COUNT; i++)
                {
                    strip.set_pixel(color, i);
                    pros::delay(500);
                    // timer.start();
                    //  while (!timer.getIsFinished())
                    //  {
                    //  }
                }
                flag = !flag;
            }
        }
    };

}
