#ifndef RECIPE_MODE_SCREENPRESENTER_HPP
#define RECIPE_MODE_SCREENPRESENTER_HPP

#include <gui/model/ModelListener.hpp>
#include <mvp/Presenter.hpp>

using namespace touchgfx;

class Recipe_mode_screenView;

class Recipe_mode_screenPresenter : public touchgfx::Presenter, public ModelListener
{
public:
    Recipe_mode_screenPresenter(Recipe_mode_screenView& v);

    /**
     * The activate function is called automatically when this screen is "switched in"
     * (ie. made active). Initialization logic can be placed here.
     */
    virtual void activate();

    /**
     * The deactivate function is called automatically when this screen is "switched out"
     * (ie. made inactive). Teardown functionality can be placed here.
     */
    virtual void deactivate();

    virtual ~Recipe_mode_screenPresenter() {}

private:
    Recipe_mode_screenPresenter();

    Recipe_mode_screenView& view;
};

#endif // RECIPE_MODE_SCREENPRESENTER_HPP
