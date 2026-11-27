#ifndef RECIPE_MODE_SCREENVIEW_HPP
#define RECIPE_MODE_SCREENVIEW_HPP

#include <gui_generated/recipe_mode_screen_screen/Recipe_mode_screenViewBase.hpp>
#include <gui/recipe_mode_screen_screen/Recipe_mode_screenPresenter.hpp>

class Recipe_mode_screenView : public Recipe_mode_screenViewBase
{
public:
    Recipe_mode_screenView();
    virtual ~Recipe_mode_screenView() {}
    virtual void setupScreen();
    virtual void tearDownScreen();
protected:
};

#endif // RECIPE_MODE_SCREENVIEW_HPP
