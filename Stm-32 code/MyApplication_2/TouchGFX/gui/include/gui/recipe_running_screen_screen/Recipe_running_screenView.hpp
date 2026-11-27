#ifndef RECIPE_RUNNING_SCREENVIEW_HPP
#define RECIPE_RUNNING_SCREENVIEW_HPP

#include <gui_generated/recipe_running_screen_screen/Recipe_running_screenViewBase.hpp>
#include <gui/recipe_running_screen_screen/Recipe_running_screenPresenter.hpp>

class Recipe_running_screenView : public Recipe_running_screenViewBase
{
public:
    Recipe_running_screenView();
    virtual ~Recipe_running_screenView() {}

    /************************************************
     * Screen Functions
     ************************************************/
    virtual void setupScreen();
    virtual void tearDownScreen();
    virtual void handleTickEvent();

    /************************************************
     * Button Functions
     ************************************************/
    virtual void playbutton();
    virtual void pausebutton();

private:

    /************************************************
     * Timer Values (seconds)
     ************************************************/
    uint16_t recipeTime;
    uint16_t currentTime;

    /************************************************
     * Tick Counter
     ************************************************/
    uint8_t tickCounter;

    /************************************************
     * Cooking State
     ************************************************/
    bool cookingRunning;
    bool cookingPaused;

    /************************************************
     * Display Update Functions
     ************************************************/
    void updateRecipeTimer();
    void updateCurrentTimer();

    /************************************************
     * Cooking Control Functions
     ************************************************/
    void stopCooking();
};

#endif // RECIPE_RUNNING_SCREENVIEW_HPP
