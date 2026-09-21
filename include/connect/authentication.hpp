// Copyright (c) 2026 Chair of Robotics (Computer Science XVII) @ Julius–Maximilians–University
//
// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

#ifndef AUTHENTICATION_HPP
#define AUTHENTICATION_HPP

#include <boost/asio/io_context.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/bind/bind.hpp>
#include <boost/date_time.hpp>

#include "connect/logger.hpp"
#include "connect/thread.hpp"

namespace authentication {
class Authentication : public Thread {
   public:
    /**
     * Retrieves the authentication information given a user key
     *
     * This is also the entry point to the ROS2 Connect authentication implementation.
     * If the userKey, nameSpace or domainId is needed for "validateAuthentication" it has to be stored by the implementation.
     *
     * @param logger logger to log with
     * @param endpoint endpoint to authenticate against, should start with "/"
     * @param host host to authenticate against
     * @param port port to authenticate against
     * @param ssl if ssl should be used to authentication
     * @param userKey user key to resolve
     * @param nameSpace the namespace this is running in
     * @param domainId the domain id this is running in
     * @return true if a valid authentication information was retrieved, false otherwise
     */
    virtual bool getAuthenticationFromUserKey(const Logger &logger, const std::string &endpoint, const std::string &host, const std::string &port, const bool ssl, const std::string &userKey, const std::string &nameSpace, const int64_t domainId) = 0;

    /**
     * Re-Validates the authentication information
     *
     * This will be called regularly after authentication initially retrieved using "getAuthenticationFromUserKey".
     * If this relays on information processed by "getAuthenticationFromUserKey", the information has to be stored by the implementation.
     *
     * @param logger logger to log with
     * @param endpoint endpoint to validate the authentication against, should start with "/"
     * @param host host to authenticate against
     * @param port port to authenticate against
     * @param ssl if ssl should be used to authentication
     * @return true if authentication is (still) valid, false otherwise
     */
    virtual bool reValidateAuthentication(const Logger &logger, const std::string &endpoint, const std::string &host, const std::string &port, const bool ssl) = 0;

    /**
     * Initializes the authentication implementation
     *
     * @param validationEndpoint the re-validation endpoint
     * @param validationHost the re-validation host
     * @param validationPort the re-validation port
     * @param validationSSL if re-validation is done using ssl
     * @param validationInterval the interval in seconds with which re-validation is taking place
     * @param remoteEndpoint the remote endpoint address this authenticates for
     * @param callback the callback function to be called when re-validation fails
     */
    void init(const std::string &validationEndpoint, const std::string &validationHost, const std::string &validationPort, const bool validationSSL, const int validationInterval, const std::string &remoteEndpoint, std::function<void()> callback) {
        this->validationEndpoint = validationEndpoint;
        this->validationHost = validationHost;
        this->validationPort = validationPort;
        this->validationSSL = validationSSL;
        this->validationInterval = validationInterval;
        this->validationFailedCallback = std::move(callback);

        this->logger.setName("authentication", remoteEndpoint);
    }

    /**
     * Returns if the authentication information is limited by an end time
     *
     * @returns if authentication information is limited by end time
     */
    bool hasEnd() const {
        return !this->end.is_special();
    }

    /**
     * Returns if this holds authentication information
     *
     * @returns if authentication information is available
     */
    bool hasUser() const {
        return !this->user.empty();
    }

    /**
     * Returns the end time of the authentication information.
     * Special values are used to specify no end.
     *
     * @returns end time of authentication or special value if none
     */
    const boost::posix_time::ptime &getEnd() const {
        return this->end;
    }

    /**
     * Returns the user principle
     *
     * @returns user principle
     */
    const std::string &getUser() const {
        return this->user;
    }

   protected:
    Authentication() = default;

    std::string user{""};
    boost::posix_time::ptime end{boost::posix_time::ptime(boost::posix_time::not_a_date_time)};

   private:
    boost::asio::io_context ioc;
    boost::asio::steady_timer validationTimer{ioc};

    int validationInterval;
    std::string validationEndpoint;
    std::string validationHost;
    std::string validationPort;
    bool validationSSL;

    std::function<void()> validationFailedCallback = []() {
    };

    Logger logger;

    /**
     * Called before the underlying thread is started.
     * This must return true for the start procedure to continue.
     * Hence this can be used to do some checks before actually starting the thread.
     *
     * @return true if thread start procedure should be continued
     */
    bool onBeforeStartThread() {
        this->ioc.restart();

        this->validationTimer.expires_after(std::chrono::seconds(this->validationInterval));
        this->validationTimer.async_wait(boost::bind(&Authentication::onValidation, this));

        return true;
    }

    /**
     * Called right after the underlying thread is stopped by setting the stopping flag to true.
     */
    void onStopThread() {
        this->ioc.stop();
        this->validationTimer.cancel();
        RCLCPP_INFO(this->logger.get(), "Stopped authentication re-validation thread");
    }

    /**
     * Timer callback function which performs re-validation of authentication
     */
    void onValidation() {
        if (!this->reValidateAuthentication(this->logger, this->validationEndpoint, this->validationHost, this->validationPort, this->validationSSL)) {
            this->validationFailedCallback();
        } else {
            this->validationTimer.expires_after(std::chrono::seconds(this->validationInterval));
            this->validationTimer.async_wait(boost::bind(&Authentication::onValidation, this));
        }
    }

    /**
     * Run method which will be executed by the underlying std::thread.
     * This method must respond to this->stopping becoming true.
     */
    void run() {
        RCLCPP_INFO(this->logger.get(), "Starte authentication re-validation thread. Authentication will be re-validated every %ds", this->validationInterval);

        while (!this->stopping) {
            // create a work guard to keep the ioc alive without it waking up the cpu
            boost::asio::executor_work_guard<boost::asio::io_context::basic_executor_type<std::allocator<void>, 0> > workGuard = boost::asio::make_work_guard(this->ioc);

            // run the ioc
            try {
                this->ioc.run();
                if (this->stopping)
                    break;
            } catch (...) {
                const std::exception_ptr p = std::current_exception();
                RCLCPP_ERROR(this->logger.get(), "I/O context unexpectedly threw an exception: %s", p ? p.__cxa_exception_type()->name() : "null");
            }

            // restart if not stopping
            if (!this->stopping) this->ioc.restart();
        }
    }
};
}  // namespace authentication

#endif  // AUTHENTICATION_HPP