#ifndef HOME_SCREENVIEW_HPP
#define HOME_SCREENVIEW_HPP

#include <gui_generated/home_screen_screen/Home_screenViewBase.hpp>
#include <gui/home_screen_screen/Home_screenPresenter.hpp>

class Home_screenView : public Home_screenViewBase
{
public:
    Home_screenView();
    virtual ~Home_screenView() {}
    virtual void setupScreen();
    virtual void tearDownScreen();
protected:
};

#endif // HOME_SCREENVIEW_HPP
