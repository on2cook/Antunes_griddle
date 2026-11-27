#include <gui/recipe_running_screen_screen/Recipe_running_screenView.hpp>
#include <touchgfx/Unicode.hpp>

Recipe_running_screenView::Recipe_running_screenView()
{
}

void Recipe_running_screenView::setupScreen()
{
    Recipe_running_screenViewBase::setupScreen();

    // Initial recipe duration (2 minutes)
    recipeTime = 30;

    // Elapsed time
    currentTime = 0;

    cookingRunning = false;
    cookingPaused = false;

    tickCounter = 0;

    updateRecipeTimer();
    updateCurrentTimer();

    play_stop_button.setPressed(false);
    Pause_button.setPressed(false);

    play_stop_button.invalidate();
    Pause_button.invalidate();
}

void Recipe_running_screenView::tearDownScreen()
{
    Recipe_running_screenViewBase::tearDownScreen();
}

void Recipe_running_screenView::handleTickEvent()
{
    if (!cookingRunning)
        return;

    if (cookingPaused)
        return;

    tickCounter++;

    // Assuming TouchGFX tick = 60Hz
    if (tickCounter >= 60)
    {
        tickCounter = 0;

        if (recipeTime > 0)
        {
            recipeTime--;
            currentTime++;

            updateRecipeTimer();
            updateCurrentTimer();
        }

        if (recipeTime == 0)
        {
            stopCooking();

            application().gotoRecipe_mode_screenScreenNoTransition();
        }
    }
}

void Recipe_running_screenView::playbutton()
{
    // First press -> Start
    if (!cookingRunning)
    {
        cookingRunning = true;
        cookingPaused = false;

        play_stop_button.setPressed(true);     // STOP (Red)
        Pause_button.setPressed(true);         // PAUSE (Blue)

        play_stop_button.invalidate();
        Pause_button.invalidate();

        return;
    }

    // Resume after pause
    if (cookingPaused)
    {
        cookingPaused = false;

        play_stop_button.setPressed(true);     // STOP
        Pause_button.setPressed(true);         // PAUSE BLUE

        play_stop_button.invalidate();
        Pause_button.invalidate();

        return;
    }

    // Already running -> STOP
    stopCooking();

    application().gotoRecipe_mode_screenScreenNoTransition();
}

void Recipe_running_screenView::pausebutton()
{
    if (!cookingRunning)
        return;

    if (cookingPaused)
        return;

    cookingPaused = true;

    // PLAY becomes green again
    play_stop_button.setPressed(false);

    // PAUSE becomes grey
    Pause_button.setPressed(false);

    play_stop_button.invalidate();
    Pause_button.invalidate();
}

void Recipe_running_screenView::stopCooking()
{
    cookingRunning = false;
    cookingPaused = false;

    play_stop_button.setPressed(false);
    Pause_button.setPressed(false);

    play_stop_button.invalidate();
    Pause_button.invalidate();
}

void Recipe_running_screenView::updateRecipeTimer()
{
    uint8_t minutes = recipeTime / 60;
    uint8_t seconds = recipeTime % 60;

    Unicode::snprintf(
        Recipe_timerBuffer,
        RECIPE_TIMER_SIZE,
        "%02d:%02d",
        minutes,
        seconds);

    Recipe_timer.invalidate();
}

void Recipe_running_screenView::updateCurrentTimer()
{
    uint8_t minutes = currentTime / 60;
    uint8_t seconds = currentTime % 60;

    Unicode::snprintf(
        Current_timeBuffer,
        CURRENT_TIME_SIZE,
        "%02d:%02d",
        minutes,
        seconds);

    Current_time.invalidate();
}
