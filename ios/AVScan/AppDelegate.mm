#import "AppDelegate.h"
#import "UI/MainScannerViewController.h"

@implementation AppDelegate

- (BOOL)application:(UIApplication *)application didFinishLaunchingWithOptions:(NSDictionary *)launchOptions {
    (void)application;
    (void)launchOptions;

    self.window = [[UIWindow alloc] initWithFrame:[[UIScreen mainScreen] bounds]];
    MainScannerViewController *rootVC = [[MainScannerViewController alloc] init];
    UINavigationController *nav = [[UINavigationController alloc] initWithRootViewController:rootVC];
    nav.navigationBar.barStyle = UIBarStyleBlack;
    nav.navigationBar.tintColor = [UIColor colorWithRed:0.35 green:0.85 blue:1.0 alpha:1.0];

    self.window.rootViewController = nav;
    [self.window makeKeyAndVisible];
    return YES;
}

- (BOOL)application:(UIApplication *)app openURL:(NSURL *)url options:(NSDictionary<UIApplicationOpenURLOptionsKey, id> *)options {
    (void)app;
    (void)options;
    if (!url || ![[url.scheme lowercaseString] isEqualToString:@"avscan"]) {
        return NO;
    }
    NSURLComponents *comps = [NSURLComponents componentsWithURL:url resolvingAgainstBaseURL:NO];
    NSMutableDictionary<NSString *, NSString *> *params = [NSMutableDictionary dictionary];
    for (NSURLQueryItem *item in comps.queryItems) {
        if (item.name && item.value) {
            params[item.name] = item.value;
        }
    }
    // Also parse Supabase OAuth URL fragment (#access_token=...&refresh_token=...)
    if (comps.fragment.length > 0) {
        NSArray<NSString *> *pairs = [comps.fragment componentsSeparatedByString:@"&"];
        for (NSString *pair in pairs) {
            NSRange eq = [pair rangeOfString:@"="];
            if (eq.location != NSNotFound) {
                NSString *k = [[pair substringToIndex:eq.location] stringByRemovingPercentEncoding];
                NSString *v = [[pair substringFromIndex:eq.location + 1] stringByRemovingPercentEncoding];
                if (k.length > 0 && v.length > 0 && !params[k]) {
                    params[k] = v;
                }
            }
        }
    }
    [[NSNotificationCenter defaultCenter] postNotificationName:@"AVScanAuthCallbackNotification"
                                                        object:nil
                                                      userInfo:params];
    return YES;
}

@end
