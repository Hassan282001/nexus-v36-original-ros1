TODO

do a test where:

pose update is noisy, true pose update is kept
based on true, where do we see the landmark?-> create measurement,
feed slam the noisy pose update with the true measurement, does it move the consensus pose closer to the true pose?


review the reference returning, should they be const sometimes?
how to handle transform fails
covariance for pose updates should be gotten from input
covariance for measaurment update should be gotten from measurement input 
if we are using output truncation in ML stack, here it is reflected as well